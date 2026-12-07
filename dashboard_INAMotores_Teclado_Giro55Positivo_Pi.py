"""Rover v2 con INA219 e INA228. Ejecutar: python dashboard_INA_Servos_Directo.py
Requiere Tkinter y pyserial para el puerto COM. Pillow es para el visor JPEG.
"""
INA_ID = 12
SERVO_ID = 11
AUTO_ID, AUTO_MAX_SPEED = 15, 50
AUTO_STATES = {0: "Detenido", 1: "Avanzando", 2: "Obstáculo: parado", 3: "Retrocediendo", 4: "Girando para esquivar",
               5: "Rebasando", 6: "Recuperando rumbo"}
AUTO_FAULTS = {10: "Sin datos recientes del LiDAR", 11: "Sin datos recientes de la IMU", 12: "Atascado tras varios intentos",
               13: "No logró completar el giro", 14: "El rumbo cambió al lado contrario: revisa servos o signo de la IMU",
               15: "Encerrado: obstáculos delante y detrás", 16: "Falló la escritura a motores o servos",
               17: "El rover dejó de recibir órdenes"}
SERVO_MIN_US, SERVO_MAX_US = 1000, 2500
SERVOS_PER_PAGE = 3
SERVO_PINS = {0: 3, 2: 10, 3: 48, 5: 47}
SERVO_TARGETS = {channel: (channel,) for channel in SERVO_PINS}
SERVO_TARGETS.update({6: (0, 5), 7: tuple(SERVO_PINS)})
SERVO_OPTIONS = {f"Servo {channel + 1} · GPIO{pin}": channel for channel, pin in SERVO_PINS.items()}
SERVO_OPTIONS.update({"Servo 1 + 6": 6, "Los 4 servos": 7})
# Valores de shunt en ohmios, en el orden de las direcciones de cada modelo.
INA219_SHUNT_OHMS = (0.100, 0.100)
INA228_SHUNT_OHMS = (0.015, 0.015)  # R015, direcciones 0x41 y 0x45
INA_SENSORS = ((0x40, "INA219"), (0x44, "INA219"), (0x41, "INA228"), (0x45, "INA228"))
INA228_BUS_MAX, INA228_SHUNT_MAX = 435200, 2097148
IDS = {1: 'Estado general', 2: 'Motores (6)', 3: 'LiDAR', 4: 'IMU BNO055', 5: 'Cámara', 6: 'Motores PWM (PCA 0x52)', 7: 'Batería', 8: 'Navegación / Star tracker', 9: 'Comunicación LoRa', 10: 'Temperatura', INA_ID: 'Sensores INA', SERVO_ID: 'Servos directos'}

# ===== protocol =====
"""v2: fixed 64-byte compact JSON. USB records have a separate variable size."""
import json
import math
import re

GET, DATA, SET, ACK, ERROR, HEARTBEAT = range(1, 7)
PROFILES = (("S · Rápido", 7, 250000, 5, 6), ("M · Intermedio", 9, 125000, 6, 8), ("E · Extendido", 11, 125000, 8, 10))
PAGE_COUNTS = {1: 1, 2: 5, 3: 13, 4: 2, 6: 2, 7: 1, 8: 2, 9: 1, 10: 1, SERVO_ID: 2, INA_ID: len(INA_SENSORS)}


def rate(index):
    _, sf, bw, cr, _ = PROFILES[index]
    return sf*bw/(2**sf)*(4/cr)


def airtime(index):
    _, sf, bw, cr, pre = PROFILES[index]
    de = int(sf == 11)
    symbols = 8+math.ceil((8*64-4*sf+28+16)/(4*(sf-2*de)))*cr
    return (pre+4.25+symbols)*2**sf/bw


def packet(origin, id, op, seq, page=0, **fields):
    return dict(v=2, r=origin, i=id, o=op, s=seq, p=page, **fields)


def integer(x, lo, hi): return type(x) is int and lo <= x <= hi


def validate(msg, origin=None):
    required = {"v", "r", "i", "o", "s", "p"}
    if type(msg) is not dict or not required <= msg.keys() or msg.keys()-required-{"d", "e"}:
        raise ValueError("Campos de trama inválidos")
    for k, lo, hi in (("v", 2, 2), ("r", 0, 1), ("i", 1, 255), ("o", 1, 6), ("s", 1, 65535), ("p", 0, 8191)):
        if not integer(msg[k], lo, hi): raise ValueError("Campo inválido: "+k)
    if origin is not None and msg["r"] != origin: raise ValueError("Origen incorrecto")
    if (msg["o"] == ERROR) != ("e" in msg): raise ValueError("Código de error ausente o inesperado")
    if "e" in msg and not integer(msg["e"], 1, 255): raise ValueError("Error inválido")
    if "d" in msg:
        d = msg["d"]
        if type(d) is list:
            if (msg["r"] == 1 and msg["i"] == INA_ID and msg["o"] == DATA and
                    2 <= msg["p"] < len(INA_SENSORS) and len(d) == 2):
                if not integer(d[0], 0, INA228_BUS_MAX) or not integer(d[1], -INA228_SHUNT_MAX, INA228_SHUNT_MAX):
                    raise ValueError("Datos INA228 fuera de rango")
            elif len(d)>6 or any(not integer(x, -65535, 65536) for x in d):
                raise ValueError("Lista de datos inválida")
        elif type(d) is str:
            if msg["i"] != 5 or msg["o"] != DATA or msg["p"] < 2 or not re.fullmatch(r"[A-Za-z0-9+/=]{4}(?:[A-Za-z0-9+/=]{4}){0,2}", d):
                raise ValueError("Fragmento Base64 inválido")
        else: raise ValueError("Datos inválidos")


def compact(msg): return json.dumps(msg, separators=(",", ":"), ensure_ascii=False, allow_nan=False).encode("utf-8")


def encode(msg):
    validate(msg); raw = compact(msg)
    if len(raw)>64: raise ValueError(f"JSON excede 64 bytes ({len(raw)}); no se trunca")
    return raw.ljust(64, b" ")


def unique(pairs):
    result = {}
    for k, v in pairs:
        if k in result: raise ValueError("Clave duplicada")
        result[k] = v
    return result


def decode(wire, origin=None):
    if len(wire)!=64: raise ValueError("El payload debe tener 64 bytes")
    raw=wire.rstrip(b" ")
    if not raw or any(x<32 or x>126 for x in raw): raise ValueError("Padding o ASCII inválido")
    msg=json.loads(raw, object_pairs_hook=unique); validate(msg, origin)
    if compact(msg)!=raw: raise ValueError("JSON no compacto")
    return msg


# ===== base_view_model =====
"""UI state and future adapter boundary; these dictionaries are not LoRa frames."""
from dataclasses import dataclass, field
import datetime
import math

MOTOR_POSITIONS = ("Delantero izquierdo", "Medio izquierdo", "Trasero izquierdo",
                   "Delantero derecho", "Medio derecho", "Trasero derecho")
SOURCES = {"unavailable": "Sin datos", "simulated": "Simulado",
           "real": "Medición recibida", "command": "Orden aplicada",
           "servo_command": "Estado y velocidades solicitadas (no medidas)"}


@dataclass
class Panel:
    status: str = "Sin consultar"
    detail: str = "Solicita datos para conocer la disponibilidad."
    source: str = "unavailable"
    updated: str = "—"
    values: dict = field(default_factory=dict)


class ViewModel:
    def __init__(self):
        self.panels = {i: Panel() for i in IDS}
        self.panels[2].values = {"motors": [dict(id=i+1, state=None, rpm=None, pwm=None,
            rpm_source="unavailable", pwm_source="unavailable") for i in range(6)]}
        self.connected = self.link = self.busy = False
        self.fault = False
        self.manual_id = self.manual_seq = None
        self.terminal = False
        self.last_heartbeat = "—"
        self.message = "Conecta la base para comenzar."
        self.rssi = self.snr = None
        self.stats = dict(tx=0, rx=0, retries=0, failed=0, invalid=0)

    def request(self, id):
        self.manual_id, self.manual_seq, self.terminal = id, None, False
        self.busy = True
        p = self.panels[id]
        p.status, p.detail = "Consultando…", "Esperando confirmación del rover."
        self.message = f"Consultando {IDS[id]}…"

    def handle(self, event):
        name, seq = event.get("event"), event.get("s")
        if name == "connected":
            self.connected = True
            self.message = "Puerto conectado. Esperando una respuesta para confirmar LoRa."
        elif name == "started":
            self.busy = True
            if self.manual_id is not None:
                self.manual_seq = seq
        elif name == "heartbeat_started":
            self.busy = True
        elif name == "stats":
            self.stats.update({k: event[k] for k in self.stats if k in event})
            self.link = bool(event.get("link"))
        elif name == "rx":
            msg = event.get("packet", {})
            id, op = msg.get("i"), msg.get("o")
            self.rssi, self.snr = event.get("rssi"), event.get("snr")
            if id == 9 and op == HEARTBEAT:
                self.last_heartbeat = datetime.datetime.now().strftime("%H:%M:%S")
            # Automatic heartbeats cannot overwrite a user's subsystem result.
            if id != self.manual_id or msg.get("s") != self.manual_seq:
                return
            p = self.panels[id]
            if op == ACK and not self.terminal:
                p.status, p.detail = "Solicitud recibida", "El rover recibió la consulta. Esperando sus datos."
            elif op == ERROR:
                self.terminal = True
                p.status = "Todavía no disponible" if msg.get("e") == 2 else "Consulta rechazada"
                p.detail = (f"El rover respondió, pero la consulta de {IDS[id]} todavía no está implementada. El enlace funciona."
                            if msg.get("e") == 2 else "El rover rechazó la solicitud.")
                self.message = p.detail
            elif op in (DATA, HEARTBEAT):
                self.terminal = True
                if id == 1 and op == DATA and msg.get("d") == [1, 0]:
                    self.apply_snapshot(1, dict(execution="En reposo", mode="Simulación"), "simulated")
                elif id == 9 and op == DATA and msg.get("d") == 1:
                    self.apply_snapshot(9, dict(ping="Respuesta recibida"), "real")
                elif id == 9 and op == HEARTBEAT and msg.get("d") == [1, 0]:
                    self.apply_snapshot(9, dict(ping="Heartbeat confirmado"), "simulated")
                else:
                    p.status, p.detail = "Formato pendiente", "Hay datos, pero falta definir su conversión a valores y unidades."
                    self.message = p.detail
        elif name in ("complete", "remote_error", "timeout"):
            self.busy = False
            if name == "timeout" and seq == self.manual_seq and self.manual_id is not None:
                p = self.panels[self.manual_id]
                p.status, p.detail = "Sin respuesta", "No llegó la respuesta completa después de los reintentos."
                self.message = p.detail
        elif name in ("busy", "serial_bad_request", "stage1_only", "encode_error", "sequence_exhausted"):
            self.busy = False
            self.message = "Base ocupada; solicita nuevamente." if name == "busy" else "La consulta no pudo enviarse. Revisa Comunicación."
            if self.manual_id is not None:
                p = self.panels[self.manual_id]
                p.status, p.detail = "Consulta no enviada", self.message
        elif name in ("radio_init_failed", "codec_failed"):
            self.busy = False
            self.fault = True
            self.message = "No se pudo iniciar la radio o el protocolo. Revisa el diagnóstico de Comunicación."
        elif name in ("transport_error", "disconnected"):
            self.connected = self.link = self.busy = False
            if name == "transport_error":
                self.message = "Error del puerto: " + event.get("message", "")
            elif not self.message.startswith("Error del puerto:"):
                self.message = "Puerto desconectado. Los valores anteriores conservan su hora de recepción."
            if self.manual_id is not None and self.panels[self.manual_id].status in ("Consultando…", "Solicitud recibida"):
                self.panels[self.manual_id].status = "Conexión interrumpida"
                self.panels[self.manual_id].detail = "La consulta no terminó antes de desconectar."

    def apply_snapshot(self, id, values, source, updated=None):
        """Future decoder calls this after assembling a complete snapshot.

        Motors: motors=[{id:1..6,state,rpm,pwm,rpm_source,pwm_source},...].
        LiDAR: nearest_mm, obstacle, points=[(angle_degrees,distance_mm),...].
        Camera: received,total,image_path (already verified local JPEG).
        All unknown/missing values stay None. This is NOT a proposed wire schema.
        """
        if id not in self.panels or source not in ("real", "simulated", "command", "servo_command") or not isinstance(values, dict):
            raise ValueError("Subsistema, datos u origen inválidos")
        if id == 2:
            motors = values.get("motors")
            if (not isinstance(motors, list) or len(motors) != 6 or
                any(not isinstance(m, dict) or type(m.get("id")) is not int for m in motors) or
                {m.get("id") for m in motors} != set(range(1, 7))):
                raise ValueError("La instantánea debe incluir los seis motores")
            normalized = []
            for motor in sorted(motors, key=lambda m: m["id"]):
                item = dict(motor)
                for metric in ("rpm", "pwm"):
                    value = item.get(metric)
                    quality = item.get(metric+"_source", source if value is not None else "unavailable")
                    if value is not None and (type(value) not in (int, float) or not math.isfinite(value)):
                        raise ValueError("Valor de motor inválido")
                    if quality not in SOURCES or (value is not None and quality == "unavailable"):
                        raise ValueError("La métrica necesita su origen")
                    item[metric], item[metric+"_source"] = value, quality
                normalized.append(item)
            values = dict(values, motors=normalized)
        if id == 3:
            points = values.get("points", [])
            if not isinstance(points, (list, tuple)) or len(points) > 4096:
                raise ValueError("Lista de puntos LiDAR inválida")
            for point in points:
                if not isinstance(point, (list, tuple)) or len(point) != 2 or any(type(x) not in (int, float) or not math.isfinite(x) for x in point):
                    raise ValueError("Cada punto necesita ángulo y distancia finitos")
            obstacle = values.get("obstacle")
            if obstacle is not None and type(obstacle) is not bool:
                raise ValueError("Detección de obstáculo inválida")
        if id == 5:
            done, total = values.get("received", 0), values.get("total", 0)
            if type(done) is not int or type(total) is not int or not 0 <= done <= total:
                raise ValueError("Progreso de cámara inválido")
        p = self.panels[id]
        p.values, p.source = values, source
        p.updated = updated or datetime.datetime.now().strftime("%H:%M:%S")
        p.status, p.detail = "Actualizado", "Últimos datos recibidos. " + SOURCES[source] + "."
        self.message = f"{IDS[id]} actualizado a las {p.updated}."


def human_event(event):
    name = event.get("event")
    if name == "rx":
        msg = event.get("packet", {})
        label = IDS.get(msg.get("i"), "Subsistema")
        if msg.get("o") == ACK:
            return f"{label}: solicitud recibida por el rover."
        if msg.get("o") == ERROR:
            return f"{label}: consulta todavía no implementada." if msg.get("e") == 2 else f"{label}: consulta rechazada."
        if msg.get("o") == HEARTBEAT:
            return "El rover respondió a la comprobación del enlace."
        return f"{label}: respuesta recibida."
    return {"connected": "Puerto conectado.", "disconnected": "Puerto desconectado.",
        "started": "Consulta iniciada.", "complete": "Consulta terminada.",
        "retry": "Reintentando…", "timeout": "Tiempo de espera agotado.",
        "ready": "Radio preparada.", "codec_ok": "Protocolo verificado.",
        "radio_reject": "Se descartó un paquete no válido.",
        "codec_failed": "Falló la autoprueba del protocolo.",
        "radio_init_failed": "No se pudo iniciar la radio.",
        "transport_error": "Error del puerto: "+event.get("message", ""),
        "busy": "Base ocupada; solicita nuevamente."}.get(name)


PreviousModel = ViewModel
previous_human_event = human_event

# ===== images =====
"""Per-fragment Base64, sequence/offset deduplication, full JPEG CRC32 and decode."""
import base64
import datetime
import io
from pathlib import Path
import zlib
import time


class Images:
    def __init__(self, folder, source="real"):
        self.folder=Path(folder); self.source=source; self.transfers={}; self.ignored=set()

    def cancel(self, seq):
        self.transfers.pop(seq,None); self.ignored.add(seq)
        if len(self.ignored)>64: self.ignored={seq}

    def accept(self,msg):
        seq,page,d=msg["s"],msg["p"],msg.get("d")
        if seq in self.ignored: return []
        if page==0:
            if type(d) is not list or len(d)!=2: raise ValueError("Metadatos JPEG inválidos")
            length,total=d
            if not 4<=length<=65536 or total!=(length+8)//9: raise ValueError("Tamaño JPEG inválido")
            old=self.transfers.get(seq)
            if old and (old["length"],old["total"])!=(length,total): raise ValueError("Transferencia cambió de tamaño")
            if not old:
                if len(self.transfers)>=2: raise ValueError("Demasiadas transferencias abiertas")
                self.transfers[seq]=dict(length=length,total=total,crc=None,parts={},started=time.monotonic())
            return [dict(event="image_progress",s=seq,received=len(self.transfers[seq]["parts"]),total=total,source=self.source)]
        t=self.transfers.get(seq)
        if t is None: raise ValueError("Fragmento sin metadatos")
        if page==1:
            if type(d) is not list or len(d)!=2 or any(type(x) is not int or not 0<=x<=65535 for x in d): raise ValueError("CRC JPEG inválido")
            crc=(d[0]<<16)|d[1]
            if t["crc"] is not None and t["crc"]!=crc: raise ValueError("El CRC cambió durante la transferencia")
            t["crc"]=crc
        else:
            index=page-2
            if not 0<=index<t["total"] or type(d) is not str: raise ValueError("Índice JPEG inválido")
            part=base64.b64decode(d,validate=True)
            expected=min(9,t["length"]-index*9)
            if len(part)!=expected or base64.b64encode(part).decode("ascii")!=d: raise ValueError("Tamaño o Base64 de fragmento inválido")
            if index in t["parts"] and t["parts"][index]!=part: raise ValueError("Fragmento duplicado distinto")
            t["parts"][index]=part
        count=len(t["parts"])
        elapsed=max(.001,time.monotonic()-t["started"])
        speed=sum(len(p) for p in t["parts"].values())/elapsed
        events=[dict(event="image_progress",s=seq,received=count,total=t["total"],source=self.source,bytes_per_second=speed)]
        if count==t["total"] and t["crc"] is not None:
            jpeg=b"".join(t["parts"][k] for k in range(t["total"]))
            if len(jpeg)!=t["length"] or zlib.crc32(jpeg)!=t["crc"]: raise ValueError("CRC32 del JPEG no coincide")
            if not jpeg.startswith(b"\xff\xd8") or not jpeg.endswith(b"\xff\xd9"): raise ValueError("JPEG sin marcadores válidos")
            from PIL import Image
            with Image.open(io.BytesIO(jpeg)) as image:
                if image.format!="JPEG": raise ValueError("La imagen reconstruida no es JPEG")
                image.load()
            self.folder.mkdir(parents=True,exist_ok=True)
            filename=f"{'simulada' if self.source=='simulated' else 'camara'}_{datetime.datetime.now():%Y%m%d_%H%M%S_%f}_{seq}.jpg"
            target=self.folder/filename
            target.write_bytes(jpeg)
            events.append(dict(event="image_complete",s=seq,path=str(target.resolve()),received=count,total=t["total"],source=self.source))
            self.cancel(seq)
        return events


# ===== telemetry =====
INA_STATUS = {
    1: "Código de error reservado (firmware anterior con multiplexor)",
    2: "Sin respuesta en esta dirección",
    3: "Configuración I²C inesperada",
    4: "Error de comunicación I²C",
    5: "Tiempo de conversión agotado",
    6: "Medición fuera de rango",
    7: "El dispositivo no se identificó como INA228",
}


class Telemetry:
    def __init__(self): self.pending = {}

    def accept(self, msg):
        id, seq, page, data = msg["i"], msg["s"], msg["p"], msg.get("d")
        if id not in PAGE_COUNTS or type(data) is not list or not 0 <= page < PAGE_COUNTS[id]:
            raise ValueError("Página de telemetría inválida")
        if id == INA_ID:
            data = self.convert_ina(page, data)
        key=(seq, id)
        if key not in self.pending and len(self.pending)>=16:
            del self.pending[next(iter(self.pending))]
        pages=self.pending.setdefault(key,{})
        if page in pages and pages[page]!=data: raise ValueError("Página duplicada con contenido distinto")
        pages[page]=data
        if len(pages)!=PAGE_COUNTS[id]: return None
        if id == INA_ID:
            return self.finish_ina(seq)
        try: values=self.convert(id,pages)
        finally: del self.pending[key]
        return dict(event="snapshot", i=id, s=seq, values=values, source="servo_command" if id in (6, SERVO_ID) else "real" if id in (3, 4, 8, 9) else "simulated")

    def finish_ina(self, seq):
        pages = self.pending.pop((seq, INA_ID), None)
        if not pages:
            return None
        values = {}
        for page in range(len(INA_SENSORS)):
            reading = pages.get(page, {"state": "Lectura no recibida"})
            values.update({f"ina{page + 1}_{key}": value for key, value in reading.items()})
        return dict(event="snapshot", i=INA_ID, s=seq, values=values, source="real")

    def convert_ina(self, page, data):
        if len(data) == 1 and data[0] in INA_STATUS:
            return {"state": INA_STATUS[data[0]]}
        if len(data) != 2:
            raise ValueError("Longitud de lectura INA inválida")
        bus_counts, shunt_counts = data
        is_ina228 = INA_SENSORS[page][1] == "INA228"
        if is_ina228:
            if not integer(bus_counts, 0, INA228_BUS_MAX) or not integer(shunt_counts, -INA228_SHUNT_MAX, INA228_SHUNT_MAX):
                raise ValueError("Lectura INA228 fuera de rango")
            bus_v = bus_counts * 0.0001953125
            shunt_v = shunt_counts * 0.000000078125
        else:
            if not integer(bus_counts, 0, 6500) or not integer(shunt_counts, -31999, 31999):
                raise ValueError("Lectura INA219 fuera de rango")
            bus_v = bus_counts * 0.004
            shunt_v = shunt_counts * 0.00001
        shunt_ohms = (INA219_SHUNT_OHMS + INA228_SHUNT_OHMS)[page]
        current_ma = 1000 * shunt_v / shunt_ohms
        return dict(state="Lectura recibida", bus_v=bus_v, shunt_mv=1000 * shunt_v,
                    input_v=bus_v + shunt_v if not is_ina228 else None,
                    current_ma=current_ma, power_mw=bus_v * current_ma)

    def convert(self,id,p):
        def take(page,count):
            d=p[page]
            if len(d)!=count: raise ValueError("Longitud de página incorrecta")
            return d
        if id==1:
            mode,state,uptime=take(0,3)
            return dict(execution="En reposo (simulado)", mode="Telemetría de prueba")
        if id==2:
            states=take(0,6); rpm=take(1,3)+take(2,3); pwm=take(3,3)+take(4,3)
            if any(not 0<=x<=255 for x in pwm) or any(not 0<=x<=999 for x in rpm): raise ValueError("Motor fuera del rango simulado")
            return dict(motors=[dict(id=k+1,state="En marcha (simulado)" if states[k] else "Detenido (simulado)",rpm=rpm[k],pwm=pwm[k],rpm_source="simulated",pwm_source="simulated") for k in range(6)])
        if id==3:
            nearest,obstacle=take(0,2)
            return dict(nearest_mm=nearest,obstacle=bool(obstacle),points=[tuple(take(k,2)) for k in range(1,13)])
        if id==4:
            heading,pitch=take(0,2); roll,=take(1,1)
            return dict(heading_deg=heading/100,pitch_deg=pitch/100,roll_deg=roll/100)
        if id==6:
            a,b=take(0,4),take(1,4)
            if a[0]!=b[0] or not integer(a[0],0,4): raise ValueError("Estado PCA inconsistente")
            pulses=a[1:]+b[1:]
            if any(not integer(x,-100,100) for x in pulses): raise ValueError("Velocidad fuera de rango")
            return dict(pca_state=a[0], **{f"servo{k}": x for k,x in enumerate(pulses)})
        if id == SERVO_ID:
            pulses = take(0, SERVOS_PER_PAGE) + take(1, SERVOS_PER_PAGE)
            if any(not integer(pulse, 0, 0) and not integer(pulse, SERVO_MIN_US, SERVO_MAX_US) for pulse in pulses):
                raise ValueError("Pulso de servo fuera de rango")
            return {f"servo{k}": pulse or None for k, pulse in enumerate(pulses)}
        if id==7:
            mv,ma,pct10=take(0,3)
            return dict(voltage_v=mv/1000,current_a=ma/1000,charge_pct=pct10/10)
        if id==8:
            x_cm,y_cm=take(0,2); heading,stars=take(1,2)
            return dict(position=f"x {x_cm/100:.2f} m · y {y_cm/100:.2f} m",orientation=f"Rumbo {heading/100:.1f}°",quality=f"{stars} estrellas detectadas")
        if id==9:
            mode,power,version=take(0,3)
            return dict(ping=f"Radio confirmada · perfil {mode} · {power} dBm · v{version}")
        if id==10:
            value,=take(0,1)
            return dict(temperature_c=value/100)


# ===== simulation =====
"""Software-only rover. Real hardware simulation values are generated in the INO."""
import base64
import io
import zlib


class SimRover:
    def __init__(self):
        self.mode=0; self.power=14; self.image=None; self.image_seq=None
        self.servo_pulses=[0]*6
        self.auto_steps=0
        self.steering_pulses = [1500 if k in SERVO_PINS else 0 for k in range(6)]

    def receive(self, wire):
        req=decode(wire,0); id,seq,p,op=req["i"],req["s"],req["p"],req["o"]
        res=packet(1,id,DATA,seq,p)
        if op==HEARTBEAT and id==9: res.update(o=HEARTBEAT,d=[self.mode,self.power,1,0])
        elif op==SET and id==9 and p==1:
            self.mode,self.power=req["d"]; res.update(o=ACK,d=[self.mode,self.power])
            for channel in SERVO_PINS: self.steering_pulses[channel] = 1500
        elif op==SET and id==14:
            a=req.get("d",[])
            if p!=0 or len(a)!=2 or any(not integer(x,-100,100) for x in a): res.update(o=ERROR,e=1)
            else:
                self.servo_pulses=[a[0]]*3+[a[1]]*3
                res.update(o=ACK,d=a)
        elif op==SET and id==AUTO_ID:
            a=req.get("d",[])
            if p!=0 or len(a)!=2 or not integer(a[0],0,AUTO_MAX_SPEED) or a[1]!=0: res.update(o=ERROR,e=1)
            else:
                self.auto_steps=self.auto_steps+1 if a[0] else 0
                state=(1,1,2,3,4,5,6)[(self.auto_steps//12)%7] if a[0] else 0   # recorrido ficticio
                res.update(o=ACK,d=[a[0],state])
        elif op==SET and id==6:
            a=req.get("d",[])
            if p!=0 or len(a)!=2 or not integer(a[0],0,6) or not integer(a[1],-100,100): res.update(o=ERROR,e=1)
            else:
                ch,us=a
                for k in (range(6) if ch==6 else [ch]): self.servo_pulses[k]=us
                res.update(o=ACK,d=a)
        elif op == SET and id == SERVO_ID:
            data = req.get("d", [])
            if p != 0 or len(data) != 2 or not integer(data[0], 0, 7) or not integer(data[1], SERVO_MIN_US, SERVO_MAX_US):
                res.update(o=ERROR, e=1)
            elif data[0] not in SERVO_TARGETS:
                res.update(o=ERROR, e=8)
            else:
                channel, pulse = data
                for target in SERVO_TARGETS[channel]:
                    self.steering_pulses[target] = pulse
                res.update(o=ACK, d=data)
        elif op==SET and id==5:
            self.image=None; self.image_seq=None; res.update(o=ACK)
        elif op!=GET: res.update(o=ERROR,e=2)
        elif id==5:
            if p==0 and self.image_seq!=seq:
                from PIL import Image, ImageDraw
                image=Image.new("RGB",(160,120),(18,44,65)); draw=ImageDraw.Draw(image)
                draw.text((12,45),"SIMULACION PC",fill=(255,255,255))
                stream=io.BytesIO(); image.save(stream,"JPEG",quality=35)
                self.image=stream.getvalue(); self.image_seq=seq
            if self.image is None or self.image_seq!=seq: res.update(o=ERROR,e=5)
            elif p==0: res["d"]=[len(self.image),(len(self.image)+8)//9]
            elif p==1:
                crc=zlib.crc32(self.image); res["d"]=[crc>>16,crc&65535]
            elif (p-2)*9<len(self.image): res["d"]=base64.b64encode(self.image[(p-2)*9:(p-1)*9]).decode()
            else: res.update(o=ERROR,e=1)
        elif id not in PAGE_COUNTS or p>=PAGE_COUNTS[id]: res.update(o=ERROR,e=2)
        else:
            drift=seq%20
            if id==1: d=[1,0,seq%3600]
            elif id==2: d=[1]*6 if p==0 else [120+drift+k+(3 if p==2 else 0) for k in range(3)] if p<=2 else [80+drift+k for k in range(3)]
            elif id==3: d=[min(900+((seq+k*7)%100)*10 for k in range(1,13)),0] if p==0 else [(p-1)*30,900+((seq+p*7)%100)*10]
            elif id==4: d=[(seq*17)%36000,150+drift] if p==0 else [-80-drift]
            elif id==6: d=[1]+self.servo_pulses[p*3:p*3+3]
            elif id==7: d=[12200+drift*10,1400+drift*5,850-drift]
            elif id==8: d=[12345+drift,-2345] if p==0 else [120+drift,90]
            elif id==9: d=[self.mode,self.power,2]
            elif id==10: d=[2450+drift*3]
            elif id == SERVO_ID:
                start = p * SERVOS_PER_PAGE
                d = self.steering_pulses[start:start + SERVOS_PER_PAGE]
            elif id==INA_ID:
                d = ([1850, 500+drift], [1250, -120-drift], [122880, 480000+drift*4], [37888, -192000])[p]
            res["d"]=d
        return encode(res)


# ===== transport =====
"""Single-owner serial thread. Reassembly and JPEG validation run outside Tk."""
import json
from pathlib import Path
import queue
import secrets
import threading
import time


class Worker(threading.Thread):
    def __init__(self,port,events):
        super().__init__(daemon=True)
        self.port,self.events=port,events
        self.commands=queue.Queue(maxsize=16); self.stopping=threading.Event()
        self.telemetry=Telemetry()
        self.images=Images(Path(__file__).resolve().parent/"captures", "simulated" if port=="SIMULACIÓN" else "real")
        self.image_seq=None
        self.drive_lock=threading.Lock()
        self.drive_latest=None
        self.drive_used=False

    def drive_set(self,left,right):
        with self.drive_lock:
            self.drive_used=True
            self.drive_latest=(time.monotonic(),left,right,False)

    def auto_set(self,speed):
        with self.drive_lock:
            self.drive_used=True
            self.drive_latest=(time.monotonic(),speed,0,True)

    def take_drive(self):
        with self.drive_lock:
            item=self.drive_latest; self.drive_latest=None
        if item is None: return None
        stamp,left,right,auto=item
        if time.monotonic()-stamp>.35: left=right=0
        # Accion propia: una base sin actualizar la rechaza en vez de mover solo un lado.
        if auto: return dict(action="auto",speed=left)
        return dict(action="drive",left=left,right=right)

    def send(self,id,op):
        command = dict(i=id, o=op)
        if id == INA_ID:
            command["all_ina"] = True
        self.commands.put_nowait(command)
    def servo_set(self,ch,us): self.commands.put_nowait(dict(i=6,o=SET,channel=ch,pulse=us))
    def steering_set(self, channel, pulse):
        self.commands.put_nowait(dict(i=SERVO_ID, o=SET, channel=channel, pulse=pulse))
    def action(self,action,**fields): self.commands.put_nowait(dict(action=action,**fields))
    def stop(self): self.stopping.set()

    def publish_snapshot(self, snapshot):
        if self.port == "SIMULACIÓN":
            snapshot["source"] = "simulated"
        self.events.put(snapshot)

    def emit(self,event):
        name=event.get("event"); seq=event.get("s")
        if name=="boot_reset":
            self.telemetry.pending.clear()
            self.images.transfers.clear()
            self.images.ignored.clear()
            self.image_seq=None
        if name in ("complete", "remote_error", "timeout") and event.get("i") == INA_ID:
            partial = self.telemetry.finish_ina(seq)
            if partial:
                self.publish_snapshot(partial)
        self.events.put(event)
        if name=="started" and event.get("kind")=="image": self.image_seq=seq
        if name in ("image_cancelled","image_failed") and seq is not None:
            self.images.cancel(seq)
            if self.image_seq==seq: self.image_seq=None
        if name=="image_sent" and self.image_seq==seq:
            self.images.cancel(seq); self.image_seq=None
            self.events.put(dict(event="image_failed",s=seq,message="La base terminó, pero faltan fragmentos o metadatos en USB. Solicita otra imagen."))
        if name=="rx":
            try:
                msg=event["packet"]
                # Never trust length/type just because it arrived through USB JSON.
                msg=decode(encode(msg),1)
                if msg["o"]==DATA:
                    if msg["i"]==5:
                        for result in self.images.accept(msg):
                            self.events.put(result)
                            if result["event"]=="image_complete": self.image_seq=None
                    else:
                        result=self.telemetry.accept(msg)
                        if result:
                            self.publish_snapshot(result)
            except (ValueError,OSError,KeyError,TypeError) as exc:
                self.events.put(dict(event="decode_error",message=str(exc)))
                if event.get("packet",{}).get("i")==5:
                    s=event["packet"]["s"]; self.images.cancel(s); self.image_seq=None
                    self.events.put(dict(event="image_failed",s=s,message=str(exc)))
                    try: self.action("cancel")
                    except queue.Full: pass

    def run(self):
        try:
            if self.port=="SIMULACIÓN": self.simulate()
            else: self.serial_loop()
        except Exception as exc: self.emit(dict(event="transport_error",message=str(exc)))
        finally: self.emit(dict(event="disconnected"))

    def serial_loop(self):
        import serial
        with serial.Serial(self.port,115200,timeout=.05,write_timeout=1) as ser:
            if self.stopping.wait(2): return
            self.emit(dict(event="connected",port=self.port))
            buffer=bytearray(); discard=False
            last_keepalive=time.monotonic()
            while not self.stopping.is_set():
                if time.monotonic()-last_keepalive>=2:
                    heartbeat=b'{"action":"keepalive"}\n'
                    if ser.write(heartbeat)!=len(heartbeat): raise OSError("Keepalive USB incompleto")
                    last_keepalive=time.monotonic()
                try:
                    command=self.take_drive()
                    if command is None: command=self.commands.get_nowait()
                    raw=json.dumps(command,separators=(",",":")).encode("ascii")+b"\n"
                    if ser.write(raw)!=len(raw): raise OSError("Escritura USB incompleta")
                except queue.Empty: pass
                for byte in ser.read(min(4096,ser.in_waiting or 1)):
                    if byte==10:
                        if not discard and buffer:
                            try:
                                event=json.loads(buffer.decode("utf-8"))
                                if isinstance(event,dict) and "event" in event: self.emit(event)
                                else: self.emit(dict(event="serial_log",message=str(event)))
                            except (ValueError,UnicodeError): self.emit(dict(event="serial_log",message=buffer.decode("utf-8",errors="replace")))
                        buffer.clear(); discard=False
                    elif byte!=13 and not discard:
                        if len(buffer)>=4096: buffer.clear(); discard=True; self.emit(dict(event="serial_overflow"))
                        else: buffer.append(byte)
            if self.drive_used:
                try: ser.write(b'{"action":"drive","left":0,"right":0}\n')
                except (OSError,serial.SerialException): pass

    def simulate(self):
        rover=SimRover(); sequence=secrets.randbelow(60000)+1; image=None
        tx=rx=0; last_stats=last_hb=0
        def next_seq():
            nonlocal sequence
            sequence=sequence%65535+1
            return sequence
        def exchange(req):
            nonlocal tx,rx
            tx+=1; wire=rover.receive(encode(req)); rx+=1
            self.emit(dict(event="rx",bytes=64,rssi=None,snr=None,packet=decode(wire,1)))
        self.emit(dict(event="connected",port=self.port))
        self.emit(dict(event="radio_profile",mode=0,power=14))
        while not self.stopping.is_set():
            now=time.monotonic()
            try:
                cmd=self.take_drive()
                if cmd is None: cmd=self.commands.get_nowait()
                action=cmd.get("action")
                if action=="drive":
                    exchange(packet(0,14,SET,next_seq(),0,d=[cmd["left"],cmd["right"]]))
                elif action=="auto":
                    exchange(packet(0,AUTO_ID,SET,next_seq(),0,d=[cmd["speed"],0]))
                elif action=="cancel":
                    if image:
                        self.emit(dict(event="image_cancelled",s=image["s"])); exchange(packet(0,5,SET,image["s"]))
                        image=None
                elif action in ("radio","sync"):
                    if image: self.emit(dict(event="busy"))
                    else:
                        self.emit(dict(event="radio_changing"))
                        if action=="radio": exchange(packet(0,9,SET,next_seq(),1,d=[cmd["mode"],cmd["power"]]))
                        exchange(packet(0,9,GET,next_seq()))
                        self.emit(dict(event="radio_applied",mode=rover.mode,power=rover.power))
                elif "i" in cmd:
                    id=cmd["i"]; seq=next_seq()
                    if id==5 and image: self.emit(dict(event="busy"))
                    else:
                        self.emit(dict(event="started",s=seq,i=id,kind="image" if id==5 else "query"))
                        if id==5:
                            exchange(packet(0,5,GET,seq,0))
                            image=dict(s=seq,p=1,total=(len(rover.image)+8)//9+2)
                        else:
                            if id==6 and cmd.get("o")==SET:
                                exchange(packet(0,6,SET,seq,0,d=[cmd["channel"],cmd["pulse"]]))
                            elif id == SERVO_ID and cmd.get("o") == SET:
                                exchange(packet(0, SERVO_ID, SET, seq, d=[cmd["channel"], cmd["pulse"]]))
                            else:
                                for page in range(PAGE_COUNTS[id]): exchange(packet(0,id,GET,seq,page))
                            self.emit(dict(event="complete",s=seq,i=id,kind="query"))
            except queue.Empty: pass
            if image:
                exchange(packet(0,5,GET,image["s"],image["p"]))
                image["p"]+=1
                if image["p"]==image["total"]:
                    self.emit(dict(event="image_sent",s=image["s"])); exchange(packet(0,5,SET,image["s"])); image=None
            if now-last_hb>3:
                exchange(packet(0,9,HEARTBEAT,next_seq())); last_hb=now
            if now-last_stats>1:
                self.emit(dict(event="stats",tx=tx,rx=rx,retries=0,failed=0,invalid=0,link=True)); last_stats=now
            self.stopping.wait(.015)


# ===== view_model =====
"""Keep the proven UI model and extend it with v2 snapshots, camera and radio."""
import datetime


class ViewModel(PreviousModel):
    def __init__(self):
        super().__init__()
        self.image_busy=False; self.radio_busy=False; self.radio_mode=0; self.radio_power=14
        self.radio_confirmed=False; self.image_progress_time=None; self.image_rate=0
        self.simulation=False
        self.ina_received=False
        self.servo_order=None
        self.servo_received=False
        self.steering_order = None
        self.steering_received = False

    def active_steering(self, seq):
        return self.busy and self.manual_id == SERVO_ID and seq is not None and seq == self.manual_seq

    def clear_ina(self, status=None, detail=None):
        panel = self.panels[INA_ID]
        panel.values, panel.source, panel.updated = {}, "unavailable", "—"
        self.ina_received = False
        if status is not None:
            panel.status, panel.detail = status, detail

    def active_ina(self, seq):
        return self.connected and self.manual_id == INA_ID and seq is not None and seq == self.manual_seq

    def request(self, id):
        super().request(id)
        if id==6:
            self.servo_order=None; self.servo_received=False
            self.panels[6].values={}; self.panels[6].source="unavailable"; self.panels[6].updated="—"
        if id == SERVO_ID:
            self.steering_order = None
            self.steering_received = False
        if id == INA_ID:
            self.ina_received = False
            self.panels[id].detail = "Esperando mediciones nuevas del rover."

    def handle(self,event):
        name=event.get("event")
        if name=="connected":
            self.simulation=event.get("port")=="SIMULACIÓN"
            self.manual_id = self.manual_seq = None
            self.clear_ina("Sin consultar", "Pulsa Actualizar INA para tomar una lectura nueva.")
        if name=="stats":
            link = bool(event.get("link"))
            if self.link and not link:
                self.clear_ina("Enlace interrumpido", "Esperando que se recupere la comunicación LoRa.")
                if self.manual_id == INA_ID:
                    self.manual_seq = None
            elif not self.link and link and self.panels[INA_ID].status in ("Enlace interrumpido", "Recuperando enlace"):
                self.clear_ina("Sin consultar", "Enlace recuperado. Pulsa Actualizar INA para tomar una lectura nueva.")
        if name=="started" and event.get("kind")=="image":
            self.image_busy=True; self.busy=False
            self.manual_id=None; self.manual_seq=None
            self.panels[5].status="Capturando en la ESP32-CAM…"
            self.panels[5].detail="Imagen de prueba generada en la PC." if self.simulation else "Esperando la respuesta del rover."
            return
        if name=="snapshot":
            id, values = event["i"], event["values"]
            if id == SERVO_ID:
                if not self.active_steering(event.get("s")):
                    return
                self.steering_received = True
                self.apply_snapshot(id, values, event["source"])
                panel = self.panels[id]
                panel.detail = "Últimos pulsos registrados por el rover."
                self.message = panel.detail
                return
            if id == INA_ID and not self.active_ina(event.get("s")):
                return
            if id==6 and (self.manual_id!=6 or self.manual_seq!=event.get("s")):
                return
            if id==6:
                values=dict(values)
                state=values["pca_state"]
                values["pca_state"]={0:"Sin iniciar",1:"Último sondeo con ACK",2:"Sin ACK en último sondeo",3:"Falló Wire1.begin",4:"Falló pwm.begin"}[state]
            self.apply_snapshot(id, values, event["source"])
            if id==6:
                self.servo_received=True
                panel=self.panels[6]; panel.status="Información de motores recibida"
                panel.detail=("Simulación. " if self.simulation else "")+values["pca_state"]+". Velocidades solicitadas; no se mide PWM ni giro."
                self.message=panel.detail
            if id == INA_ID:
                self.ina_received = True
                total = len(INA_SENSORS)
                found = sum(f"ina{n}_bus_v" in values for n in range(1, total + 1))
                panel = self.panels[id]
                panel.status = f"{found} de {total} sensores INA con lectura"
                panel.detail = ("Consulta de prueba en la PC." if self.simulation else
                                "Lecturas solicitadas por LoRa a los cuatro INA en I²C directo, sin multiplexor.")
                if not found:
                    panel.source = "unavailable"
                self.message = panel.status
            return
        if name=="image_progress":
            previous=self.message
            values=dict(received=event["received"],total=event["total"])
            self.apply_snapshot(5,values,event["source"])
            self.panels[5].status="Recibiendo fotografía…"
            self.panels[5].detail="Se valida cada fragmento y el CRC32 del archivo completo."
            self.image_busy=True
            self.image_rate=event.get("bytes_per_second",0)
            if self.manual_id not in (None,5): self.message=previous
            return
        if name=="image_complete":
            self.apply_snapshot(5,dict(received=event["received"],total=event["total"],image_path=event["path"]),event["source"])
            self.panels[5].detail="JPEG completo: CRC32 y decodificación verificados."
            self.image_busy=False; self.busy=False
            return
        if name in ("image_cancelled","image_failed"):
            self.image_busy=False; self.busy=False
            p=self.panels[5]
            old_detail=p.detail if p.status=="Solicitud rechazada" else "No llegó una imagen completa. Puedes solicitar otra."
            p.status="Transferencia cancelada" if name=="image_cancelled" else "No se recibió la imagen"
            p.detail=event.get("message",old_detail if name=="image_failed" else "Puedes solicitar una fotografía nueva."); self.message=p.detail
            return
        if name=="radio_changing":
            self.radio_busy=True; self.message="Coordinando el perfil de ambas radios…"; return
        if name=="boot_reset":
            self.clear_ina("Sin consultar", "La base se reinició. Esperando una lectura nueva.")
            if self.busy and self.manual_id is not None:
                panel = self.panels[self.manual_id]
                panel.status, panel.detail = "Consulta interrumpida", "La base se reinició durante la consulta."
            if self.image_busy:
                panel = self.panels[5]
                panel.status, panel.detail = "Transferencia interrumpida", "La base se reinició durante la transferencia."
            self.manual_id=self.manual_seq=None
            self.link=self.radio_confirmed=self.radio_busy=self.busy=self.image_busy=False
            self.fault=True
            self.message="La base se reinició. Esperando su radio…"
            return
        if name=="radio_restarting":
            self.clear_ina("Recuperando enlace", "Esperando que la base vuelva a comunicarse con el rover.")
            if self.manual_id == INA_ID:
                self.manual_seq = None
            self.link=self.radio_confirmed=self.radio_busy=False
            self.fault=True
            self.message="La base está reiniciando su módulo LoRa…"
            return
        if name=="ready":
            if self.fault:
                self.fault=False
                self.message="Radio de la base preparada. Comprobando enlace con el rover…"
            return
        if name=="radio_profile":
            self.radio_mode=event["mode"]; self.radio_power=event["power"]; self.radio_confirmed=False; return
        if name=="radio_applied":
            self.radio_mode=event["mode"]; self.radio_power=event["power"]
            self.radio_confirmed=True; self.radio_busy=False
            self.message="Perfil de radio confirmado con ida y vuelta."; return
        if name=="radio_failed":
            self.radio_busy=False; self.radio_confirmed=False
            self.message="No se confirmó el perfil. La base seguirá comprobando el enlace."; return
        if name=="rx":
            msg=event.get("packet",{})
            self.rssi,self.snr=event.get("rssi"),event.get("snr")
            if msg.get("v")==2:
                if msg.get("i") == SERVO_ID:
                    if not self.active_steering(msg.get("s")):
                        return
                    panel = self.panels[SERVO_ID]
                    if msg.get("o") == ACK and self.steering_order is not None and msg.get("d") == list(self.steering_order):
                        channel, pulse = self.steering_order
                        values = dict(panel.values)
                        values.update({f"servo{k}": pulse for k in SERVO_TARGETS[channel]})
                        self.apply_snapshot(SERVO_ID, values, "simulated" if self.simulation else "servo_command")
                        panel.status = "Orden confirmada por el rover"
                        panel.detail = "El rover confirmó el pulso PWM solicitado."
                        self.steering_received = True
                        self.message = panel.detail
                    elif msg.get("o") == ERROR:
                        panel.status = "Solicitud rechazada"
                        panel.detail = {
                            1: "Servo o pulso inválido (1000–2500 µs).",
                            2: "Función no disponible.",
                            7: "La salida PWM del GPIO no está disponible.",
                            8: "El servo seleccionado no tiene un GPIO asignado.",
                        }.get(msg.get("e"), "Error del rover.")
                        self.steering_received = True
                        self.message = panel.detail
                    return
                if msg.get("i")==6 and msg.get("s")==self.manual_seq and self.manual_id==6:
                    if msg.get("o")==ACK and self.servo_order is not None and msg.get("d")==list(self.servo_order):
                        ch,us=self.servo_order
                        self.servo_received=True
                        self.apply_snapshot(6,{f"servo{k}":us for k in (range(6) if ch==6 else [ch])},"simulated" if self.simulation else "servo_command")
                        panel=self.panels[6]; panel.status="Orden recibida por el rover"
                        panel.detail="Velocidad solicitada tras ACK I²C previo. No se verifica la escritura ni el giro. Solicita datos para ver los seis drivers."
                        self.message=panel.detail
                        return
                    if msg.get("o")==ERROR:
                        self.servo_received=True
                        panel=self.panels[6]; panel.status="Solicitud rechazada"
                        panel.detail={1:"Driver o velocidad inválidos (driver 0-5/Todos, velocidad -100 a 100 %).",2:"Función no disponible.",6:"PCA 0x52 sin ACK tras tres sondeos I²C.",7:"No se pudo inicializar el PCA. Solicita datos para ver la etapa.",8:"Teclado activo o parada pendiente; desarma y espera."}.get(msg.get("e"),"Error del rover.")
                        self.message=panel.detail
                        return
                if msg.get("o")==ERROR:
                    if msg.get("i") == INA_ID and not self.active_ina(msg.get("s")):
                        return
                    p=self.panels.get(msg.get("i"))
                    if p:
                        p.status="Solicitud rechazada"
                        p.detail={1:"Petición o página inválida.",2:"Función no disponible.",3:"Cancela la imagen antes de cambiar la radio.",4:"No se pudo capturar: revisa alimentación, flex y cámara.",5:"La imagen venció; solicita una nueva."}.get(msg.get("e"),"Error del rover.")
                        if msg.get("i") == INA_ID and msg.get("e") == 2:
                            p.detail = "Carga rover_ina219.ino en la PCB y vuelve a consultar."
                        self.message=p.detail
                if msg.get("o")==HEARTBEAT:
                    self.last_heartbeat=datetime.datetime.now().strftime("%H:%M:%S")
                    d=msg.get("d",[])
                    if type(d) is list and len(d)==4 and 0<=d[0]<=2 and 2<=d[1]<=20:
                        self.radio_mode,self.radio_power=d[:2]; self.radio_confirmed=True
                # v2 DATA is an implicit ACK. Only assembled snapshots update fields.
                return
        if name in ("transport_error","disconnected"):
            self.image_busy=self.radio_busy=False; self.radio_confirmed=False
            if self.manual_id == INA_ID:
                self.manual_id = self.manual_seq = None
            self.clear_ina("Desconectado", "Conecta la base para tomar una lectura nueva.")
        if name=="busy": self.radio_busy=False
        if (name in ("complete", "remote_error", "timeout") and event.get("i") == SERVO_ID
                and self.active_steering(event.get("s"))):
            self.busy = False
            if name == "timeout" or not self.steering_received:
                panel = self.panels[SERVO_ID]
                panel.status = "Sin respuesta completa"
                panel.detail = "No se confirmó la orden o consulta de los servos por LoRa."
                self.message = panel.detail
            self.steering_order = None
            self.manual_id = self.manual_seq = None
            return
        if (name in ("complete", "remote_error", "timeout") and event.get("i")==6
                and self.manual_id==6 and event.get("s")==self.manual_seq):
            self.busy=False
            if name=="timeout" or not self.servo_received:
                panel=self.panels[6]; panel.status="Sin respuesta completa"
                panel.detail="No se confirmó la orden o consulta; verifica físicamente antes de repetir."
                self.message=panel.detail
            self.servo_order=None; self.manual_seq=None
            return
        if (name in ("complete", "remote_error", "timeout") and event.get("i") == INA_ID
                and self.active_ina(event.get("s"))):
            panel = self.panels[INA_ID]
            if name == "timeout" and self.ina_received:
                self.busy = False
                panel.detail = "Se agotó el tiempo de espera de al menos una respuesta LoRa."
            else:
                if not self.ina_received:
                    self.clear_ina()
                super().handle(event)
                if name == "complete" and not self.ina_received:
                    panel.status = "Lectura incompleta"
                    panel.detail = "Falta una respuesta INA válida. Pulsa Actualizar INA para repetir."
                    self.message = panel.detail
            self.manual_seq = None
            return
        super().handle(event)


def human_event(event):
    name=event.get("event")
    if name=="rx" and event.get("packet",{}).get("i")==5: return None
    return {"radio_changing":"Coordinando la configuración de ambas radios.",
            "radio_restarting":"Reinicio del módulo LoRa de la base.",
            "boot_reset":f"Arranque de la base · código de reinicio ESP32 {event.get('detail', '—')}.",
            "tx_error":"La radio de la base no completó una transmisión.",
            "radio_applied":"Perfil de radio confirmado.", "radio_failed":"No se confirmó el perfil de radio.",
            "image_complete":"Fotografía reconstruida y verificada.", "image_failed":"La fotografía no se completó.",
            "image_cancelled":"Transferencia cancelada.", "decode_error":"Datos descartados: "+event.get("message","")}.get(name) or previous_human_event(event)


# ===== dashboard_v2_signal =====
"""Rover v2 with scrolling and live RSSI/SNR plots. Run dashboard_v2_signal.py."""
from collections import deque
import datetime
import json
import math
from pathlib import Path
import queue
import tkinter as tk
from tkinter import ttk, messagebox, filedialog

BG, FG, MUTED, BLUE = "#edf2f7", "#172b42", "#586b80", "#1465b8"
INA_REFRESH_PAUSE = 2.0


class Dashboard:
    def __init__(self, root):
        self.root = root
        root.title("Rover v2 · Sensores INA")
        height=min(920,max(600,root.winfo_screenheight()-100))
        root.geometry(f"1260x{height}"); root.minsize(1100, 600)
        root.configure(bg=BG)
        self.model = ViewModel()
        self.worker = None
        self.events = queue.Queue()
        self.selected = INA_ID
        self.port = tk.StringVar(value="SIMULACIÓN")
        self.connection = tk.StringVar(value="Puerto desconectado")
        self.link = tk.StringVar()
        self.result = tk.StringVar()
        self.title = tk.StringVar(); self.status = tk.StringVar()
        self.detail = tk.StringVar(); self.meta = tk.StringVar()
        self.metrics = tk.StringVar(); self.signal = tk.StringVar()
        self.heartbeat_text = tk.StringVar(); self.camera_text = tk.StringVar()
        self.raw_visible = tk.BooleanVar(value=False)
        self.ina_auto = tk.BooleanVar(value=False)
        self.next_ina_refresh = 0.0
        self.radio_choice = tk.StringVar(value=PROFILES[0][0])
        self.radio_power_choice = tk.StringVar(value="14")
        self.radio_info = tk.StringVar(); self.radio_active = tk.StringVar()
        self.fields, self.nav, self.pages = {}, {}, {}
        self.image_ref = None; self.image_path = None; self.local_preview = False
        self._wheel_remainder = 0.0
        self.signal_samples = deque(maxlen=100)
        self.signal_total = 0
        self.signal_window = tk.StringVar(value="100")
        self.signal_history_text = tk.StringVar()
        self.signal_canvases = {}
        self.signal_summaries = {}
        self.drive_armed=False; self.drive_confirmed=False; self.drive_keys=set()
        self.drive_last_send=0.0; self.drive_last_ack=0.0
        self.drive_note=tk.StringVar(value="Desarmado · pulsa Activar teclado")
        self.drive_ack_note=tk.StringVar(value="Sin ACK de teclado")
        self.drive_focus_pending=False
        self.drive_speed=tk.IntVar(value=10)
        self.drive_cooldown=0.0
        self.drive_turn=tk.BooleanVar(value=False)
        self.auto_armed=False; self.auto_confirmed=False; self.auto_last_send=0.0; self.auto_last_ack=0.0
        self.auto_speed=tk.IntVar(value=20)
        self.auto_note=tk.StringVar(value="Autónomo detenido")
        self.build()
        self.refresh_ports(); self.select(INA_ID)
        root.after(60, self.poll)
        root.protocol("WM_DELETE_WINDOW", self.close)

    @property
    def busy(self):
        return self.model.busy

    def build(self):
        style = ttk.Style(); style.theme_use("clam")
        style.configure("TFrame", background=BG)
        style.configure("TLabel", background=BG, foreground=FG, font=("Segoe UI", 10))
        style.configure("TButton", font=("Segoe UI", 10), padding=(10, 7))
        style.configure("Accent.TButton", background=BLUE, foreground="white")
        style.map("Accent.TButton", background=[("active", "#0d519a"), ("disabled", "#b1c2d2")])
        style.configure("Card.TFrame", background="white")
        style.configure("Card.TLabel", background="white", foreground=FG)
        style.configure("Small.TLabel", background="white", foreground=MUTED, font=("Segoe UI", 9))
        style.configure("Value.TLabel", background="white", foreground=FG, font=("Segoe UI", 20, "bold"))
        top = ttk.Frame(self.root, padding=(18, 12)); top.pack(fill="x")
        ttk.Label(top, text="ROVER", font=("Segoe UI", 22, "bold")).pack(side="left")
        ttk.Label(top, text="Panel de telemetría", foreground=MUTED).pack(side="left", padx=15)
        self.link_label = ttk.Label(top, textvariable=self.link, font=("Segoe UI", 11, "bold"))
        self.link_label.pack(side="right")
        conn = ttk.Frame(self.root, padding=(18, 0, 18, 10)); conn.pack(fill="x")
        self.ports = ttk.Combobox(conn, textvariable=self.port, width=18, state="readonly")
        self.ports.pack(side="left", padx=(0, 6))
        for text, action in (("Buscar puertos", self.refresh_ports), ("Conectar", self.connect),
                             ("Limpiar y desconectar", self.disconnect)):
            ttk.Button(conn, text=text, command=action).pack(side="left", padx=4)
        self.ping = ttk.Button(conn, text="Comprobar enlace", command=lambda: self.send(9, GET))
        self.ping.pack(side="left", padx=4)
        ttk.Label(conn, textvariable=self.connection).pack(side="right")
        radio = ttk.Frame(self.root, padding=(18, 0, 18, 8)); radio.pack(fill="x")
        ttk.Label(radio, text="LoRa 433 MHz").grid(row=0,column=0,padx=(0,7),sticky="w")
        choice = ttk.Combobox(radio,textvariable=self.radio_choice,values=[p[0] for p in PROFILES],state="readonly",width=19)
        choice.grid(row=0,column=1,padx=4); choice.bind("<<ComboboxSelected>>",lambda event:self.update_radio_info())
        ttk.Label(radio,text="Potencia dBm").grid(row=0,column=2,padx=5)
        ttk.Combobox(radio,textvariable=self.radio_power_choice,values=list(range(2,21)),state="readonly",width=5).grid(row=0,column=3,padx=4)
        self.apply_radio_button=ttk.Button(radio,text="Aplicar en ambas placas",command=self.apply_radio)
        self.apply_radio_button.grid(row=0,column=4,padx=5)
        self.scan_button=ttk.Button(radio,text="Buscar enlace",command=lambda:self.change_radio(sync=True))
        self.scan_button.grid(row=0,column=5,padx=4)
        ttk.Label(radio,textvariable=self.radio_info,foreground=MUTED).grid(row=1,column=0,columnspan=6,sticky="w",pady=(5,0))
        ttk.Label(radio,textvariable=self.radio_active,foreground=BLUE).grid(row=2,column=0,columnspan=6,sticky="w",pady=2)
        self.update_radio_info()
        # A Canvas viewport keeps the natural height of the content, instead of
        # clipping the lower motor cards when the screen or DPI leaves less room.
        viewport = ttk.Frame(self.root)
        viewport.pack(fill="both", expand=True)
        self.body_canvas = tk.Canvas(viewport, bg=BG, highlightthickness=0,
                                     borderwidth=0, yscrollincrement=24)
        self.body_scrollbar = ttk.Scrollbar(viewport, orient="vertical",
                                            command=self.body_canvas.yview)
        self.body_scrollbar.pack(side="right", fill="y")
        self.body_canvas.pack(side="left", fill="both", expand=True)
        self.body_canvas.configure(yscrollcommand=self.body_scrollbar.set)
        self.body_frame = ttk.Frame(self.body_canvas, padding=(18, 0))
        self.body_window = self.body_canvas.create_window(0, 0, window=self.body_frame,
                                                         anchor="nw")
        self.body_frame.bind("<Configure>", self._update_scroll_region)
        self.body_canvas.bind("<Configure>", self._resize_body)
        self.root.bind_all("<MouseWheel>", self._scroll_wheel, add="+")
        self.root.bind_all("<Button-4>", self._scroll_wheel, add="+")
        self.root.bind_all("<Button-5>", self._scroll_wheel, add="+")
        body = self.body_frame
        sidebar = ttk.Frame(body); sidebar.pack(side="left", fill="y", padx=(0, 14))
        ttk.Label(sidebar, text="SUBSISTEMAS", foreground=MUTED, font=("Segoe UI", 9, "bold")).pack(anchor="w", pady=9)
        for id in (1, INA_ID, 2, 3, 4, 7, 5, 6, SERVO_ID, 8, 10, 9):
            text = "Motores" if id == 2 else "Navegación" if id == 8 else IDS[id]
            self.nav[id] = ttk.Button(sidebar, text=text, width=20, command=lambda id=id: self.select(id))
            self.nav[id].pack(fill="x", pady=3)
        ttk.Button(sidebar, text="Movimiento", command=self.show_movement).pack(fill="x", pady=(18, 4))
        ttk.Label(sidebar, text="Sin datos significa que\nno llegó una medición.\nNo se sustituye por cero.", foreground=MUTED, font=("Segoe UI", 9)).pack(anchor="w", pady=15)
        right = ttk.Frame(body); right.pack(side="left", fill="both", expand=True)
        row = ttk.Frame(right); row.pack(fill="x", pady=7)
        ttk.Label(row, textvariable=self.title, font=("Segoe UI", 23, "bold")).pack(side="left")
        self.get_button = ttk.Button(row, text="Solicitar datos", command=self.query, style="Accent.TButton")
        self.get_button.pack(side="right")
        summary = ttk.Frame(right, padding=12, style="Card.TFrame"); summary.pack(fill="x", pady=(0, 10))
        ttk.Label(summary, textvariable=self.status, style="Card.TLabel", font=("Segoe UI", 12, "bold")).pack(anchor="w")
        ttk.Label(summary, textvariable=self.detail, style="Card.TLabel", wraplength=820).pack(anchor="w", pady=4)
        ttk.Label(summary, textvariable=self.meta, style="Small.TLabel").pack(anchor="w")
        self.content = ttk.Frame(right); self.content.pack(fill="both", expand=True)
        for id in IDS:
            self.pages[id] = ttk.Frame(self.content)
        self.build_generic(1, (("execution", "Estado del rover", ""), ("mode", "Origen del estado", "")))
        self.build_motors(); self.build_lidar(); self.build_camera(); self.build_communication()
        self.build_generic(4, (("heading_deg", "Rumbo", "°"), ("pitch_deg", "Inclinación longitudinal", "°"), ("roll_deg", "Inclinación lateral", "°")))
        self.build_generic(7, (("voltage_v", "Voltaje", "V"), ("current_a", "Corriente", "A"), ("charge_pct", "Carga", "%")))
        self.build_servos()
        self.build_steering_servos()
        self.build_generic(8, (("position", "Posición calculada", ""), ("orientation", "Orientación", ""), ("quality", "Calidad", "")))
        self.build_generic(10, (("temperature_c", "Temperatura", "°C"),))
        self.build_ina()
        self.movement = ttk.Frame(self.content)
        ttk.Label(self.movement,text="Control por teclado · motores PCA 0x52",font=("Segoe UI",14,"bold")).pack(anchor="w",pady=10)
        ttk.Label(self.movement,text="M1 invertido; M3 usa PWM 12/13. Confirma que 0 % detiene físicamente los seis motores. Prueba con ruedas levantadas y corte físico de potencia accesible.",wraplength=770).pack(anchor="w",pady=5)
        auto=ttk.LabelFrame(self.movement,text="Modo autónomo · esquiva a 20 cm y recupera el rumbo",padding=10); auto.pack(fill="x",pady=8)
        ttk.Label(auto,text="El rover avanza solo hasta que pulses DETENER, Espacio o Esc, o se pierda el enlace. Necesita LiDAR e IMU de la Raspberry Pi y perfil S. Primero prueba con las ruedas levantadas.",wraplength=740).pack(anchor="w")
        row_auto=ttk.Frame(auto); row_auto.pack(fill="x",pady=6)
        ttk.Label(row_auto,text="Velocidad (%)").pack(side="left")
        self.auto_spin=ttk.Spinbox(row_auto,from_=5,to=AUTO_MAX_SPEED,increment=5,textvariable=self.auto_speed,width=5); self.auto_spin.pack(side="left",padx=8)
        self.auto_button=ttk.Button(row_auto,text="Iniciar autónomo",command=self.arm_auto,style="Accent.TButton"); self.auto_button.pack(side="left",padx=8)
        tk.Button(row_auto,text="DETENER",bg="#a92d32",fg="white",font=("Segoe UI",12,"bold"),padx=18,command=lambda:self.disarm_drive("STOP solicitado.")).pack(side="left",padx=8)
        ttk.Label(auto,textvariable=self.auto_note,wraplength=740,font=("Segoe UI",11,"bold")).pack(anchor="w")
        self.root.bind_all("<Escape>",self.auto_key,add="+"); self.root.bind_all("<space>",self.auto_key,add="+")
        options=ttk.Frame(self.movement); options.pack(fill="x",pady=8)
        ttk.Label(options,text="Velocidad máxima de prueba (%)").pack(side="left")
        self.drive_spin=ttk.Spinbox(options,from_=5,to=100,increment=5,textvariable=self.drive_speed,width=5); self.drive_spin.pack(side="left",padx=8)
        self.drive_turn_check=ttk.Checkbutton(self.movement,text="Habilitar giro diferencial (solo si mecánica y lados 1–3 / 4–6 verificados)",variable=self.drive_turn); self.drive_turn_check.pack(anchor="w",pady=5)
        self.drive_arm_button=ttk.Button(self.movement,text="Activar teclado",command=self.arm_drive,style="Accent.TButton"); self.drive_arm_button.pack(anchor="w",pady=8)
        self.drive_pad=tk.Label(self.movement,takefocus=True,text="W / ↑   Avance\nA / ←   Izquierda     S / ↓   Reversa     D / →   Derecha\nEspacio o Esc: detener y desarmar\nMantén la tecla presionada; suelta para detener.",bg="white",fg=FG,padx=18,pady=20,justify="center",highlightthickness=2,highlightbackground=MUTED,highlightcolor=BLUE)
        self.drive_pad.pack(fill="x",pady=8)
        self.drive_pad.bind("<KeyPress>",self.drive_press)
        self.drive_pad.bind("<KeyRelease>",self.drive_release)
        self.drive_pad.bind("<FocusOut>",lambda e:self.disarm_drive("Foco perdido; parada solicitada.") if self.drive_armed and not self.drive_focus_pending else None)
        tk.Button(self.movement,text="STOP · DESARMAR",bg="#a92d32",fg="white",font=("Segoe UI",14,"bold"),pady=14,command=lambda:self.disarm_drive("STOP solicitado.")).pack(fill="x",pady=8)
        ttk.Label(self.movement,textvariable=self.drive_note,wraplength=770).pack(anchor="w",pady=8)
        ttk.Label(self.movement,textvariable=self.drive_ack_note,wraplength=770).pack(anchor="w",pady=4)
        ttk.Label(self.movement,text="Perfil S rápido. Giro diferencial: A = izquierda +PWM / derecha +55% del PWM seleccionado; D = izquierda +55% del PWM seleccionado / derecha +PWM. Verifica sentido real y corriente. No controla servos. La parada electrónica no sustituye un corte físico.",wraplength=770).pack(anchor="w")
        footer = ttk.Frame(self.root, padding=(18, 10)); footer.pack(fill="x")
        ttk.Label(footer, textvariable=self.result, wraplength=1150, foreground=MUTED).pack(anchor="w")

    def card(self, page, title, row, col):
        page.columnconfigure(col, weight=1, uniform="cards")
        card = ttk.Frame(page, padding=13, style="Card.TFrame")
        card.grid(row=row, column=col, sticky="nsew", padx=5, pady=5)
        ttk.Label(card, text=title, style="Card.TLabel", font=("Segoe UI", 10, "bold")).pack(anchor="w")
        return card

    def _update_scroll_region(self, event=None):
        bounds=self.body_canvas.bbox("all")
        if bounds:
            self.body_canvas.configure(scrollregion=bounds)

    def _resize_body(self, event):
        self.body_canvas.itemconfigure(self.body_window, width=event.width)
        self._update_scroll_region()

    def _scroll_wheel(self, event):
        # Scroll only while the pointer is over this viewport. Text logs and
        # selectors keep their own wheel behavior; radio settings are unaffected.
        try:
            widget=self.root.winfo_containing(event.x_root,event.y_root)
        except (tk.TclError,KeyError):
            return
        if widget is None:
            return
        if widget.winfo_class() in ("Text","Listbox","TCombobox","Spinbox","TSpinbox"):
            return
        node=widget
        while node is not None and node is not self.body_canvas:
            node=getattr(node,"master",None)
        if node is None:
            return
        if self.body_canvas.yview()==(0.0,1.0):
            return
        button=getattr(event,"num",None)
        if button in (4,5):
            steps=-3 if button==4 else 3
        else:
            delta=getattr(event,"delta",0)
            scale=1 if self.root.tk.call("tk","windowingsystem")=="aqua" else 120
            self._wheel_remainder-=delta/scale*3
            steps=int(self._wheel_remainder)
            self._wheel_remainder-=steps
        if steps:
            self.body_canvas.yview_scroll(steps,"units")
        return "break"

    def _scroll_to_top(self):
        self._wheel_remainder=0.0
        self._update_scroll_region()
        self.body_canvas.yview_moveto(0)

    def field(self, parent, id, key, label, unit="", small=False):
        if label:
            ttk.Label(parent, text=label, style="Small.TLabel").pack(anchor="w", pady=(10, 2))
        var = tk.StringVar(value="—")
        self.fields[(id, key)] = (var, unit)
        ttk.Label(parent, textvariable=var, style="Small.TLabel" if small else "Value.TLabel").pack(anchor="w", pady=2)

    def build_generic(self, id, items):
        page = self.pages[id]
        for index, (key, title, unit) in enumerate(items):
            self.field(self.card(page, title, 0, index), id, key, "Último valor", unit)
        text = "Datos SIMULADOS de prueba. Con COM real los genera el rover. En SIMULACIÓN los genera la PC."
        ttk.Label(page, text=text, wraplength=800, foreground=MUTED).grid(row=1, column=0, columnspan=len(items), sticky="w", padx=6, pady=15)

    def build_servos(self):
        page=self.pages[6]
        box=ttk.LabelFrame(page,text="Control de velocidad PWM de motores por LoRa",padding=10)
        box.grid(row=0,column=0,columnspan=3,sticky="ew",padx=5,pady=5)
        ttk.Label(box,text="Driver").grid(row=0,column=0,sticky="w",padx=6)
        self.servo_channel=ttk.Combobox(box,values=[str(k+1) for k in range(6)]+["Todos"],state="readonly",width=10)
        self.servo_channel.current(0); self.servo_channel.grid(row=0,column=1,padx=6)
        ttk.Label(box,text="Velocidad (%)").grid(row=1,column=0,sticky="w",padx=6)
        self.servo_value=tk.IntVar(value=0)
        ttk.Scale(box,from_=-100,to=100,orient="horizontal",length=300,variable=self.servo_value,
                  command=lambda v:self.servo_value.set(int(round(float(v))))).grid(row=1,column=1,padx=6)
        ttk.Spinbox(box,from_=-100,to=100,increment=5,textvariable=self.servo_value,width=6).grid(row=1,column=2,padx=6)
        self.servo_send=ttk.Button(box,text="Enviar velocidad",style="Accent.TButton",command=self.send_servo)
        self.servo_send.grid(row=1,column=3,padx=8)
        ttk.Label(box,text="M1: canales invertidos. M3: PWM 12/13. 0 = ambas salidas OFF solicitadas. Arranque: todos en 0. El PCA9685 (0x52) puede mantener el PWM sin LoRa. Prueba sin carga.",wraplength=750).grid(row=2,column=0,columnspan=4,sticky="w",pady=8)
        state=ttk.Frame(page,padding=10,style="Card.TFrame"); state.grid(row=1,column=0,columnspan=3,sticky="ew",padx=5,pady=5)
        self.field(state,6,"pca_state","PCA9685 0x52 · último estado registrado",small=True)
        for k in range(6):
            pos,neg=(0,1) if k==0 else (13,12) if k==2 else (2*k+1,2*k)
            self.field(self.card(page,f"Driver {k+1} (+ PWM {pos} / − PWM {neg})",2+k//3,k%3),6,f"servo{k}","Última velocidad solicitada","%")
        ttk.Label(page,text="No se mide giro ni ancho de PWM. — indica sin dato.",wraplength=750).grid(row=4,column=0,columnspan=3,sticky="w",padx=6,pady=10)

    def build_steering_servos(self):
        page = self.pages[SERVO_ID]
        box = ttk.LabelFrame(page, text="Control manual de servos · GPIO directos ESP32-S3", padding=14)
        box.grid(row=0, column=0, sticky="ew", padx=5, pady=5)
        ttk.Label(box, text="Servo").grid(row=0, column=0, sticky="w", padx=6, pady=6)
        self.steering_channel = ttk.Combobox(box, values=list(SERVO_OPTIONS), state="readonly", width=20)
        self.steering_channel.current(0)
        self.steering_channel.grid(row=0, column=1, padx=6, pady=6)
        ttk.Label(box, text="Pulso (µs)").grid(row=1, column=0, sticky="w", padx=6)
        self.steering_value = tk.IntVar(value=1500)
        ttk.Scale(box, from_=SERVO_MIN_US, to=SERVO_MAX_US, orient="horizontal", length=380, variable=self.steering_value,
                  command=lambda value: self.steering_value.set(int(round(float(value))))).grid(row=1, column=1, padx=6)
        ttk.Spinbox(box, from_=SERVO_MIN_US, to=SERVO_MAX_US, increment=10,
                    textvariable=self.steering_value, width=8).grid(row=1, column=2, padx=6)
        self.steering_send = ttk.Button(box, text="Enviar posición", style="Accent.TButton", command=self.send_steering)
        self.steering_send.grid(row=1, column=3, padx=8)
        presets = ttk.Frame(box)
        presets.grid(row=2, column=0, columnspan=4, sticky="w", pady=(12, 4))
        self.steering_buttons = [self.steering_send]
        for label, pulse in (("Izquierda", 1000), ("Centro", 1500), ("Derecha", 2000)):
            button = ttk.Button(presets, text=f"{label} · {pulse} µs", command=lambda pulse=pulse: self.steering_preset(pulse))
            button.pack(side="left", padx=4)
            self.steering_buttons.append(button)
        ttk.Label(box, text="PWM a 50 Hz. Los grupos envían el mismo pulso a todos los servos seleccionados. Los valores muestran el último pulso registrado por el rover.",
                  wraplength=750).grid(row=3, column=0, columnspan=4, sticky="w", pady=8)
        cards = ttk.Frame(page)
        cards.grid(row=1, column=0, sticky="ew", padx=5, pady=5)
        for k in range(6):
            pin = f"GPIO{SERVO_PINS[k]}" if k in SERVO_PINS else "Sin conexión"
            card = self.card(cards, f"Servo {k + 1} · {pin}", k // 3, k % 3)
            self.field(card, SERVO_ID, f"servo{k}", "Último pulso", "µs")

    def build_ina(self):
        page = self.pages[INA_ID]
        controls = ttk.Frame(page)
        controls.grid(row=0, column=0, columnspan=2, sticky="ew", padx=5, pady=(0, 6))
        ttk.Checkbutton(controls, text="Lectura continua", variable=self.ina_auto,
                        command=self.toggle_ina_auto).pack(side="left")
        ttk.Label(controls, text=f"Pausa de {INA_REFRESH_PAUSE:g} s entre consultas en esta pantalla.",
                  foreground=MUTED).pack(side="left", padx=10)
        for index, (address, model) in enumerate(INA_SENSORS):
            card = self.card(page, f"{model} · 0x{address:02X}", 1 + index // 2, index % 2)
            prefix = f"ina{index + 1}_"
            self.field(card, INA_ID, prefix + "state", "Estado", small=True)
            second_field = ("input_v", "Voltaje en VIN+", "V") if model == "INA219" else (
                "shunt_mv", "Caída en el shunt", "mV")
            for key, label, unit in (
                ("bus_v", "Voltaje de bus", "V"),
                second_field,
                ("current_ma", "Corriente", "mA"),
                ("power_mw", "Potencia en el bus", "mW"),
            ):
                self.field(card, INA_ID, prefix + key, label, unit)

    def build_motors(self):
        page = self.pages[2]
        ttk.Label(page, text="Los seis motores juntos · RPM: velocidad · PWM: valor recibido del controlador", wraplength=810).grid(row=0, column=0, columnspan=3, sticky="w", pady=6)
        for index, position in enumerate(MOTOR_POSITIONS):
            card = self.card(page, f"M{index+1} · {position}", index//3+1, index%3)
            self.field(card, 2, f"m{index+1}_state", "Estado", small=True)
            for metric, label, unit in (("rpm", "Velocidad", "RPM"), ("pwm", "PWM recibido", "")):
                self.field(card, 2, f"m{index+1}_{metric}", label, unit)
                self.field(card, 2, f"m{index+1}_{metric}_source", "", small=True)
        ttk.Label(page, text="En esta versión RPM, PWM y estados son SIMULADOS; no se accionan motores.\nLos seis motores se actualizan al recibir todas las páginas de la consulta.", foreground=MUTED).grid(row=3, column=0, columnspan=3, sticky="w", padx=6, pady=10)

    def build_lidar(self):
        page = self.pages[3]
        row = ttk.Frame(page); row.pack(fill="x")
        self.field(self.card(row, "Distancia más cercana", 0, 0), 3, "nearest_mm", "Lectura", "mm")
        self.field(self.card(row, "Obstáculo", 0, 1), 3, "obstacle", "Detección")
        self.lidar_canvas = tk.Canvas(page, height=220, bg="#132941", highlightthickness=0)
        self.lidar_canvas.pack(fill="both", expand=True, pady=12)
        self.lidar_canvas.bind("<Configure>", lambda event: self.draw_lidar())
        ttk.Label(page, text="Sectores del LiDAR de la Raspberry Pi (WiFi al ESP32, luego LoRa). Sin datos de la Pi aparece «Función no disponible».", wraplength=820, foreground=MUTED).pack(anchor="w")

    def build_camera(self):
        page = self.pages[5]
        ttk.Button(page, text="Abrir JPEG local…", command=self.preview_local).pack(anchor="e")
        self.cancel_button=ttk.Button(page,text="Cancelar recepción",command=self.cancel_image)
        self.cancel_button.pack(anchor="e",pady=3)
        self.progress = ttk.Progressbar(page, maximum=1, value=0); self.progress.pack(fill="x", pady=(12, 5))
        ttk.Label(page, textvariable=self.camera_text).pack(anchor="w")
        self.image_label = tk.Label(page, text="Todavía no se recibió una imagen", bg="#132941", fg="#dce8f3", font=("Segoe UI", 14), height=12)
        self.image_label.pack(fill="both", expand=True, pady=12)
        ttk.Label(page, text="La PCB ESP32-S3 de esta prueba responde que la cámara no está disponible. SIMULACIÓN genera un JPEG de prueba en la PC.", foreground=MUTED, wraplength=820).pack(anchor="w")

    def build_communication(self):
        page = self.pages[9]
        for var in (self.heartbeat_text, self.signal, self.metrics):
            ttk.Label(page, textvariable=var).pack(anchor="w", pady=5)
        ttk.Label(page, text="Fallidas = consultas que agotaron sus intentos, no pérdida exacta de paquetes.", foreground=MUTED).pack(anchor="w", pady=4)
        controls=ttk.Frame(page)
        controls.pack(fill="x",pady=(12,4))
        ttk.Label(controls,text="Historial de señal · últimas").pack(side="left")
        count=ttk.Combobox(controls,textvariable=self.signal_window,values=("50","100"),width=5,state="readonly")
        count.pack(side="left",padx=6)
        count.bind("<<ComboboxSelected>>",self.draw_signal_plots)
        ttk.Label(controls,text="muestras").pack(side="left")
        ttk.Button(controls,text="Limpiar gráficas",command=self.clear_signal_history).pack(side="right")
        ttk.Label(page,textvariable=self.signal_history_text,foreground=MUTED,wraplength=820).pack(anchor="w",pady=4)
        for key,title in (("rssi","RSSI · potencia recibida en la base (dBm)"),("snr","SNR · relación señal / ruido en la base (dB)")):
            frame=ttk.Frame(page,padding=10,style="Card.TFrame")
            frame.pack(fill="x",pady=5)
            ttk.Label(frame,text=title,style="Card.TLabel",font=("Segoe UI",11,"bold")).pack(anchor="w")
            summary=tk.StringVar(value="Sin muestras")
            self.signal_summaries[key]=summary
            ttk.Label(frame,textvariable=summary,style="Small.TLabel").pack(anchor="w",pady=4)
            canvas=tk.Canvas(frame,height=185,bg="white",highlightthickness=0)
            canvas.pack(fill="x")
            canvas.bind("<Configure>",self.draw_signal_plots)
            self.signal_canvases[key]=canvas
        ttk.Label(page, text="Actividad", font=("Segoe UI", 11, "bold")).pack(anchor="w", pady=6)
        self.log = tk.Text(page, height=8, state="disabled", bg="white", fg=FG, font=("Segoe UI", 10), relief="flat")
        self.log.pack(fill="both", expand=True)
        ttk.Checkbutton(page, text="Mostrar paquetes y diagnóstico técnico", variable=self.raw_visible, command=self.toggle_raw).pack(anchor="w", pady=6)
        self.packet_view = tk.Text(page, height=6, state="disabled", bg="#132941", fg="#dce8f3", font=("Consolas", 9))

    def record_signal(self,event):
        if event.get("event")!="rx":
            return
        def finite(value):
            return float(value) if type(value) in (int,float) and math.isfinite(value) else None
        rssi,snr=finite(event.get("rssi")),finite(event.get("snr"))
        if rssi is None and snr is None:
            return
        self.signal_total+=1
        self.signal_samples.append((self.signal_total,rssi,snr))

    def clear_signal_history(self):
        self.signal_samples.clear()
        self.signal_total=0
        self.draw_signal_plots()

    def draw_signal_plots(self,event=None):
        if self.selected!=9:
            return
        limit=int(self.signal_window.get())
        samples=list(self.signal_samples)[-limit:]
        if samples:
            state="En vivo" if self.model.connected else "Historial conservado · puerto desconectado"
            self.signal_history_text.set(f"{state} · mostrando {len(samples)} de hasta {limit} muestras · una muestra por paquete recibido. Se limpia al conectar de nuevo.")
        else:
            self.signal_history_text.set("Esperando mediciones reales de la base. En SIMULACIÓN no se inventan valores RSSI/SNR.")
        for key,column,unit,color,min_span in (("rssi",1,"dBm",BLUE,10),("snr",2,"dB","#168369",6)):
            canvas=self.signal_canvases[key]
            canvas.delete("all")
            w,h=max(canvas.winfo_width(),340),max(canvas.winfo_height(),185)
            left,right,top,bottom=58,w-20,18,h-42
            canvas.create_rectangle(left,top,right,bottom,outline="#d5dee8")
            canvas.create_text(left,top-10,text=unit,anchor="w",fill=MUTED,font=("Segoe UI",9))
            canvas.create_text((left+right)/2,h-7,text="Paquete recibido · orden de llegada",fill=MUTED,font=("Segoe UI",9))
            valid=[(index,sample[column]) for index,sample in enumerate(samples) if sample[column] is not None]
            if not valid:
                self.signal_summaries[key].set("Sin muestras")
                canvas.create_text((left+right)/2,(top+bottom)/2,text=f"Esperando muestras {key.upper()}",fill=MUTED,font=("Segoe UI",11))
                continue
            values=[value for _,value in valid]
            latest=samples[-1][column]
            last_text=f"{latest:.2f} {unit}" if latest is not None else "sin dato"
            self.signal_summaries[key].set(f"Último: {last_text}   ·   Mín: {min(values):.2f}   ·   Máx: {max(values):.2f}   ·   Promedio: {sum(values)/len(values):.2f} {unit}")
            mid=(min(values)+max(values))/2
            span=max(max(values)-min(values),min_span)
            low=math.floor(mid-span*.65)
            high=math.ceil(mid+span*.65)
            def x(index):
                return (left+right)/2 if len(samples)==1 else left+index*(right-left)/(len(samples)-1)
            def y(value):
                return bottom-(value-low)*(bottom-top)/(high-low)
            for tick in range(5):
                value=low+(high-low)*tick/4
                py=y(value)
                canvas.create_line(left,py,right,py,fill="#e6ebf1")
                canvas.create_text(left-7,py,text=f"{value:.1f}",anchor="e",fill=MUTED,font=("Segoe UI",9))
            ticks=sorted({round((len(samples)-1)*k/4) for k in range(5)})
            for index in ticks:
                px=x(index)
                canvas.create_line(px,top,px,bottom,fill="#f0f3f7")
                canvas.create_text(px,bottom+13,text=str(samples[index][0]),fill=MUTED,font=("Segoe UI",9))
            # Missing metrics break a segment instead of becoming false zeros.
            run=[]
            def draw_run():
                if len(run)>=4:
                    canvas.create_line(*run,fill=color,width=2)
                elif run:
                    px,py=run
                    canvas.create_oval(px-2,py-2,px+2,py+2,fill=color,outline="")
            for index,sample in enumerate(samples):
                value=sample[column]
                if value is None:
                    draw_run(); run=[]
                else:
                    run.extend((x(index),y(value)))
            draw_run()
            last_index,last_value=valid[-1]
            px,py=x(last_index),y(last_value)
            canvas.create_oval(px-3,py-3,px+3,py+3,fill=color,outline="white")

    def toggle_raw(self):
        if self.raw_visible.get(): self.packet_view.pack(fill="both", expand=True)
        else: self.packet_view.pack_forget()

    def select(self, id):
        if self.drive_armed or self.auto_armed: self.disarm_drive("Cambio de panel; parada solicitada.")
        self.selected = id
        for page in list(self.pages.values()) + [self.movement]: page.pack_forget()
        self.pages[id].pack(fill="both", expand=True)
        for key, button in self.nav.items(): button.configure(style="Accent.TButton" if key == id else "TButton")
        self.render()
        self.root.after_idle(self._scroll_to_top)

    def show_movement(self):
        self.selected = None
        for page in self.pages.values(): page.pack_forget()
        self.movement.pack(fill="both", expand=True)
        self.title.set("Movimiento"); self.status.set("Control por teclado")
        self.detail.set("Activa el teclado y mantén una tecla. El rover solicita parada si deja de recibir órdenes nuevas.")
        self.meta.set("Porcentajes solicitados, no velocidad medida")
        self.render()
        self.root.after_idle(self._scroll_to_top)

    def render(self):
        m = self.model
        self.result.set(m.message)
        profile=PROFILES[m.radio_mode]
        self.radio_active.set(f"{'Confirmado' if m.radio_confirmed else 'Local / sin confirmar'} · {profile[0]} · {m.radio_power} dBm")
        prefix="LoRa simulado" if m.simulation else "LoRa"
        self.link.set(prefix+(": conectado" if m.link else ": sin confirmar"))
        self.link_label.configure(foreground="#167445" if m.link else MUTED)
        self.signal.set(f"RSSI {m.rssi} dBm · SNR {m.snr} dB" if m.rssi is not None else "RSSI / SNR: sin medición disponible")
        self.metrics.set(" · ".join(f"{title}: {m.stats[key]}" for key, title in (("tx", "Enviados"), ("rx", "Recibidos"), ("retries", "Reintentos"), ("failed", "Fallidas"), ("invalid", "Inválidos"))))
        self.heartbeat_text.set("Última comprobación del rover: " + m.last_heartbeat)
        self.set_actions()
        if self.selected is None: return
        id, p = self.selected, m.panels[self.selected]
        self.title.set("Los seis motores" if id == 2 else IDS[id])
        self.status.set(p.status); self.detail.set(p.detail)
        self.meta.set(f"Origen: {SOURCES[p.source]}   ·   Última actualización: {p.updated}")
        self.get_button.configure(text={5: "Solicitar imagen", INA_ID: "Actualizar INA"}.get(id, "Solicitar datos"))
        if id == SERVO_ID:
            self.get_button.configure(text="Consultar pulsos")
        values = dict(p.values)
        if id == 2:
            for motor in p.values.get("motors", []):
                for key in ("state", "rpm", "pwm"): values[f"m{motor['id']}_{key}"] = motor.get(key)
                for key in ("rpm_source", "pwm_source"): values[f"m{motor['id']}_{key}"] = SOURCES[motor.get(key, "unavailable")]
        for (field_id, key), (var, unit) in self.fields.items():
            if field_id != id: continue
            value = values.get(key)
            if key == "obstacle" and type(value) is bool: value = "Detectado" if value else "No detectado"
            text = "Sin datos" if value is None and key.endswith("state") else "—" if value is None else f"{value:g}" if type(value) in (int, float) else str(value)
            var.set(text + (" "+unit if unit and (value is not None or id != INA_ID) else ""))
        if id == 3: self.draw_lidar()
        if id == 9: self.draw_signal_plots()
        if id == 5:
            done, total = values.get("received", 0), values.get("total", 0)
            self.progress.configure(maximum=max(1, total), value=done)
            if not self.local_preview:
                speed=self.model.image_rate
                suffix=f" · {speed:.1f} bytes JPEG/s" if speed else ""
                self.camera_text.set((f"{done} de {total} fragmentos"+suffix) if total else "Sin transferencia · 0 fragmentos recibidos")
            if values.get("image_path") and values["image_path"] != self.image_path:
                self.show_image(values["image_path"], local=False)

    def draw_lidar(self):
        c = self.lidar_canvas; c.delete("all")
        w, h = max(c.winfo_width(), 400), max(c.winfo_height(), 200)
        cx, cy, radius = w/2, h/2, min(w, h)*.4
        for fraction in (.33, .66, 1):
            r = radius*fraction; c.create_oval(cx-r, cy-r, cx+r, cy+r, outline="#36506b")
        c.create_line(cx-radius, cy, cx+radius, cy, fill="#36506b")
        c.create_line(cx, cy-radius, cx, cy+radius, fill="#36506b")
        points = self.model.panels[3].values.get("points", [])
        valid = [(a, d) for a, d in points if type(a) in (int, float) and type(d) in (int, float) and math.isfinite(a) and math.isfinite(d) and d > 0]
        if not valid:
            c.create_text(cx, cy, text="Esperando lecturas LiDAR", fill="#dce8f3", font=("Segoe UI", 13)); return
        maximum = max(d for a, d in valid)
        for a, d in valid:
            r = radius*d/maximum; x, y = cx+r*math.sin(math.radians(a)), cy-r*math.cos(math.radians(a))
            c.create_oval(x-3, y-3, x+3, y+3, fill="#42d6b0", outline="")
        c.create_text(10, 12, text=f"Escala: {maximum:g} mm · 0° arriba", anchor="w", fill="#dce8f3")

    def preview_local(self):
        path = filedialog.askopenfilename(title="Vista previa JPEG local", filetypes=[("JPEG", "*.jpg *.jpeg")])
        if path: self.show_image(path, local=True)

    def show_image(self, path, local=False):
        try:
            from PIL import Image, ImageTk
            with Image.open(path) as source:
                if source.format != "JPEG": raise ValueError("Selecciona una imagen JPEG")
                source.load(); picture = source.convert("RGB")
            picture.thumbnail((780, 300)); self.image_ref = ImageTk.PhotoImage(picture)
            self.image_label.configure(image=self.image_ref, text="", height=0)
            self.image_path, self.local_preview = path, local
            self.camera_text.set(("Vista previa local · " if local else "JPEG reconstruido · ") + Path(path).name)
        except ImportError: messagebox.showerror("Visor JPEG", "Instala Pillow: python -m pip install Pillow")
        except (OSError, ValueError) as exc: messagebox.showerror("JPEG inválido", str(exc))

    def can_query(self):
        return self.model.connected and time.monotonic()>=self.drive_cooldown and not (self.drive_armed or self.auto_armed or self.model.busy or self.model.fault or self.model.radio_busy)

    def set_actions(self):
        state = "normal" if self.can_query() else "disabled"
        self.ping.configure(state=state)
        self.get_button.configure(state=state if self.selected is not None and not (self.selected==5 and self.model.image_busy) else "disabled")
        config_state=state if not self.model.image_busy else "disabled"
        self.apply_radio_button.configure(state=config_state); self.scan_button.configure(state=config_state)
        self.servo_send.configure(state=state if self.model.link and not self.model.image_busy else "disabled")
        for button in self.steering_buttons:
            button.configure(state=state if self.model.link and not self.model.image_busy else "disabled")
        self.cancel_button.configure(state="normal" if self.model.image_busy and self.model.connected else "disabled")
        self.drive_arm_button.configure(state="normal" if self.can_query() and self.model.link and not self.model.image_busy and self.model.radio_confirmed and self.model.radio_mode==0 else "disabled")
        self.drive_spin.configure(state="disabled" if self.drive_armed else "normal")
        self.auto_button.configure(state=str(self.drive_arm_button.cget("state")))
        self.auto_spin.configure(state="disabled" if self.auto_armed else "normal")
        self.drive_turn_check.configure(state="disabled" if self.drive_armed else "normal")

    def update_radio_info(self):
        index=[p[0] for p in PROFILES].index(self.radio_choice.get())
        _,sf,bw,cr,pre=PROFILES[index]
        self.radio_info.set(f"Seleccionado: SF{sf} · BW {bw/1000:g} kHz · CR 4/{cr} · preámbulo {pre} · tasa nominal {rate(index):.1f} bit/s · trama 64 B: {airtime(index)*1000:.1f} ms")

    def apply_radio(self): self.change_radio(sync=False)

    def change_radio(self,sync=False):
        if self.drive_armed or self.auto_armed: return
        if not self.worker or not self.worker.is_alive(): return
        try:
            if sync: self.worker.action("sync")
            else: self.worker.action("radio",mode=[p[0] for p in PROFILES].index(self.radio_choice.get()),power=int(self.radio_power_choice.get()))
            self.model.radio_busy=True; self.model.message="Esperando coordinación de ambas radios…"; self.render()
        except queue.Full: messagebox.showerror("Cola llena","Espera a que termine la solicitud actual.")

    def cancel_image(self):
        if self.worker:
            try: self.worker.action("cancel")
            except queue.Full: messagebox.showerror("Cola llena","Intenta cancelar nuevamente.")

    def refresh_ports(self):
        ports = ["SIMULACIÓN"]
        try:
            from serial.tools import list_ports
            ports += [p.device for p in list_ports.comports()]
        except ImportError: pass
        self.ports["values"] = ports
        if self.port.get() not in ports: self.port.set(ports[0])

    def connect(self):
        if self.worker and self.worker.is_alive(): return
        self.clear_signal_history()
        self.model.busy = self.model.fault = False; self.model.manual_id = self.model.manual_seq = None
        self.model.image_busy=self.model.radio_busy=False; self.model.radio_confirmed=False
        self.connection.set("Conectando…"); self.events = queue.Queue()
        self.worker = Worker(self.port.get(), self.events); self.worker.start()

    def disconnect(self):
        self.disarm_drive("Desconectado; parada solicitada.")
        closing = self.worker is not None and self.worker.is_alive()
        if self.worker: self.worker.stop()
        if not closing:
            self.worker = None
            self.events = queue.Queue()
        self.ina_auto.set(False)
        self.next_ina_refresh = 0.0
        self.model = ViewModel()
        self.model.message = "Sesión de telemetría cerrada."
        self.image_ref = self.image_path = None
        self.local_preview = False
        self.image_label.configure(image="", text="Sin imagen", height=12)
        self.clear_signal_history()
        for widget in (self.log, self.packet_view):
            widget.configure(state="normal")
            widget.delete("1.0", "end")
            widget.configure(state="disabled")
        self.connection.set("Desconectando…" if closing else "Puerto desconectado")
        self.render()

    def send(self, id, op, automatic=False):
        if not self.can_query() or not self.worker or not self.worker.is_alive(): return
        try:
            self.worker.send(id, op); self.model.request(id)
            if id==5:
                self.local_preview=False; self.image_path=None
                self.image_label.configure(image="",text="Capturando una fotografía nueva…",height=12)
                self.model.panels[5].values={"received":0,"total":0}
            if id != self.selected: self.select(id)
            self.render()
        except queue.Full:
            if not automatic:
                messagebox.showerror("Solicitud pendiente", "Espera a que termine la consulta actual.")

    def steering_preset(self, pulse):
        self.steering_value.set(pulse)
        self.send_steering()

    def send_steering(self):
        if not self.can_query() or not self.model.link or self.model.image_busy or not self.worker or not self.worker.is_alive(): return
        try:
            ch = SERVO_OPTIONS[self.steering_channel.get()]
            us = int(self.steering_value.get())
            if not integer(us, SERVO_MIN_US, SERVO_MAX_US): raise ValueError()
        except (ValueError, KeyError, tk.TclError):
            messagebox.showerror("Pulso inválido", "Selecciona un servo asignado y un pulso entero entre 1000 y 2500 µs.")
            return
        if (ch in (6,7) or us<1100 or us>2400) and not messagebox.askyesno("Verificar recorrido","¿Confirmas que el mecanismo está libre y que el servo admite este pulso? Prueba primero cerca de 1500 µs y amplía gradualmente."): return
        try:
            self.worker.steering_set(ch, us)
            self.model.request(SERVO_ID)
            self.model.steering_order = (ch, us)
            self.render()
        except queue.Full:
            messagebox.showerror("Solicitud pendiente", "Espera a que termine la consulta actual.")

    def send_servo(self):
        if not self.can_query() or not self.model.link or self.model.image_busy or not self.worker or not self.worker.is_alive(): return
        try:
            ch=6 if self.servo_channel.get()=="Todos" else int(self.servo_channel.get())-1
            us=int(self.servo_value.get())
            if not integer(ch,0,6) or not integer(us,-100,100): raise ValueError()
        except (ValueError,tk.TclError):
            messagebox.showerror("Velocidad inválida","Selecciona un driver y una velocidad entera de -100 a 100 %."); return
        if (ch==6 or abs(us)>50) and not messagebox.askyesno("Verificar seguridad","¿Confirmas que los motores pueden girar con seguridad (ruedas en el aire, alimentación correcta)?"): return
        try:
            self.worker.servo_set(ch,us); self.model.request(6); self.model.servo_order=(ch,us); self.render()
        except queue.Full:
            messagebox.showerror("Solicitud pendiente","Espera a que termine la consulta actual.")

    def arm_drive(self):
        if not self.can_query() or not self.model.link or self.model.image_busy or not self.model.radio_confirmed or self.model.radio_mode!=0 or not self.worker or not self.worker.is_alive(): return
        try:
            speed=int(self.drive_speed.get())
            if not 5<=speed<=100: raise ValueError()
        except (ValueError,tk.TclError):
            messagebox.showerror("Velocidad","Usa entre 5 y 100 %."); return
        if not self.model.simulation and not messagebox.askyesno("Seguridad","¿Se comprobó que el 0 % detiene las seis ruedas (incluida la 3), están levantadas y hay corte físico de potencia? No activar si falta alguna condición."): return
        if speed>30 and not self.model.simulation and not messagebox.askyesno("PWM alto",f"Seleccionaste {speed} %. ¿Confirmas que ya verificaste la parada y que la alimentación y los drivers soportan la carga? Prueba primero a menor velocidad."): return
        self.drive_armed=True; self.drive_confirmed=False; self.drive_keys.clear()
        self.drive_limit=speed; self.drive_allow_turn=bool(self.drive_turn.get())
        self.drive_last_ack=time.monotonic(); self.drive_last_send=0
        self.drive_focus_pending=True
        self.drive_note.set("Esperando ACK de parada inicial…")
        self.drive_ack_note.set("Sin ACK de teclado")
        self.render()
        self.root.after(150,self.focus_drive)

    def focus_drive(self):
        if not self.drive_armed: return
        # Activacion solicitada por clic: devolver foco al pad tras cerrar el dialogo.
        self.drive_pad.focus_force()
        self.root.after(80,self.finish_drive_focus)

    def finish_drive_focus(self):
        if not self.drive_armed: return
        self.drive_focus_pending=False
        self.drive_tick()

    def arm_auto(self):
        if not self.can_query() or not self.model.link or self.model.image_busy or not self.model.radio_confirmed or self.model.radio_mode!=0 or not self.worker or not self.worker.is_alive(): return
        try:
            speed=int(self.auto_speed.get())
            if not 5<=speed<=AUTO_MAX_SPEED: raise ValueError()
        except (ValueError,tk.TclError):
            messagebox.showerror("Velocidad",f"Usa entre 5 y {AUTO_MAX_SPEED} %."); return
        if not self.model.simulation and not messagebox.askyesno("Modo autónomo",f"El rover se moverá SOLO al {speed} %. ¿Está el área despejada de personas y tienes a mano el corte físico de potencia?"): return
        self.auto_armed=True; self.auto_confirmed=False; self.auto_limit=speed
        self.auto_last_ack=time.monotonic(); self.auto_last_send=0
        self.auto_note.set("Esperando ACK de parada inicial…")
        self.render()

    def disarm_auto(self,reason):
        if not self.auto_armed: return
        self.auto_armed=False; self.auto_confirmed=False
        self.drive_cooldown=time.monotonic()+1.6
        if self.worker and self.worker.is_alive(): self.worker.auto_set(0)
        self.auto_note.set("Autónomo detenido · "+reason)
        self.root.after(1650,self.render); self.render()

    def auto_key(self,event):
        if self.auto_armed: self.disarm_auto("STOP con teclado.")

    def auto_tick(self):
        if not self.auto_armed: return
        now=time.monotonic()
        if not self.worker or not self.worker.is_alive() or not self.model.connected or not self.model.link or self.model.radio_mode!=0 or self.model.fault:
            self.disarm_auto("Enlace no disponible."); return
        if now-self.auto_last_ack>1.5: self.disarm_auto("Sin ACK del rover en 1.5 s."); return
        if now-self.auto_last_send<.18: return
        self.worker.auto_set(self.auto_limit if self.auto_confirmed else 0); self.auto_last_send=now

    def auto_reply(self,msg):
        if msg.get("o")==ERROR:
            why={1:"Orden inválida o perfil distinto de S",2:"El firmware del rover no tiene modo autónomo",6:"Falló escritura I²C",7:"Motores o servos sin inicializar",8:"Sesión vencida: vuelve a iniciar"}.get(msg.get("e"),"Error remoto")
            self.disarm_auto(why); return
        data=msg.get("d")
        if msg.get("o")!=ACK or type(data) is not list or len(data)!=2: return
        speed,state=data; self.auto_last_ack=time.monotonic()
        if speed==0: self.auto_confirmed=True; return
        if state in AUTO_FAULTS: self.disarm_auto(AUTO_FAULTS[state]); return
        self.auto_note.set(f"Autónomo · {AUTO_STATES.get(state,state)} · {speed} %")

    def disarm_drive(self,reason="Desarmado"):
        self.disarm_auto(reason)
        was=self.drive_armed; self.drive_armed=False; self.drive_confirmed=False; self.drive_keys.clear()
        self.drive_focus_pending=False
        if was:
            self.drive_cooldown=time.monotonic()+1.6
            if self.worker and self.worker.is_alive(): self.worker.drive_set(0,0)
            self.root.after(1650,self.render)
        self.drive_note.set(reason)
        if was: self.render()

    @staticmethod
    def drive_direction(key):
        return {"w":"up","up":"up","s":"down","down":"down","a":"left","left":"left","d":"right","right":"right"}.get(key.lower())

    def drive_press(self,event):
        if not self.drive_armed: return
        key=event.keysym.lower()
        if key in ("space","escape"):
            self.disarm_drive("STOP solicitado; teclado desarmado."); return "break"
        direction=self.drive_direction(key)
        if direction:
            if self.drive_confirmed and key not in self.drive_keys:
                self.drive_keys.add(key)
                self.drive_last_send=0; self.drive_tick()
            return "break"

    def drive_release(self,event):
        key=event.keysym.lower()
        if self.drive_armed and self.drive_direction(key):
            self.drive_keys.discard(key); self.drive_last_send=0; self.drive_tick(); return "break"

    def drive_tick(self):
        if not self.drive_armed or self.drive_focus_pending: return
        now=time.monotonic()
        if self.root.focus_get()!=self.drive_pad:
            self.disarm_drive("Sin foco en el recuadro; parada solicitada. Vuelve a activar teclado."); return
        if not self.worker or not self.worker.is_alive() or not self.model.connected or not self.model.link or self.model.radio_mode!=0 or self.model.fault:
            self.disarm_drive("Enlace no disponible; parada solicitada."); return
        if now-self.drive_last_ack>1.5:
            self.disarm_drive("Sin ACK i=14 en 1.5 s; parada solicitada. Comprueba el rover."); return
        if now-self.drive_last_send<.18: return
        directions={self.drive_direction(k) for k in self.drive_keys}
        direction=next(iter(directions)) if self.drive_confirmed and len(directions)==1 else None
        n=self.drive_limit
        inner=(n*55+50)//100
        left,right={"up":(n,n),"down":(-n,-n),"left":(n,inner),"right":(inner,n)}.get(direction,(0,0))
        if direction in ("left","right") and not self.drive_allow_turn: left=right=0
        self.worker.drive_set(left,right); self.drive_last_send=now
        if self.drive_confirmed: self.drive_note.set(f"Solicitado: izquierda {left}% · derecha {right}% (no medido).")

    def query(self):
        if self.selected is not None: self.send(self.selected, GET)

    def toggle_ina_auto(self):
        if self.ina_auto.get():
            self.next_ina_refresh = 0.0

    def maybe_refresh_ina(self):
        if (not self.ina_auto.get() or self.selected != INA_ID or not self.model.link
                or self.model.image_busy or not self.can_query()):
            return
        now = time.monotonic()
        if now >= self.next_ina_refresh:
            self.next_ina_refresh = now + INA_REFRESH_PAUSE
            self.send(INA_ID, GET, automatic=True)

    @staticmethod
    def append(widget, text, limit=300):
        widget.configure(state="normal"); widget.insert("end", text+"\n")
        lines = int(widget.index("end-1c").split(".")[0])
        if lines > limit: widget.delete("1.0", f"{lines-limit}.0")
        widget.see("end"); widget.configure(state="disabled")

    def poll(self):
        changed = False
        reading_ina = self.model.busy and self.model.manual_id == INA_ID
        for _ in range(150):
            try: event = self.events.get_nowait()
            except queue.Empty: break
            name = event.get("event")
            if self.worker is not None and self.worker.stopping.is_set():
                if name == "disconnected":
                    self.worker = None
                    self.events = queue.Queue()
                    self.connection.set("Puerto desconectado")
                    break
                continue
            changed = True; self.record_signal(event); self.model.handle(event)
            if self.auto_armed:
                if name=="rx" and event.get("packet",{}).get("i")==AUTO_ID: self.auto_reply(event["packet"])
                elif name in ("drive_error","drive_timeout","serial_bad_request","encode_error","transport_error","disconnected","boot_reset","radio_restarting"):
                    self.disarm_auto("La base rechazó la orden: actualiza su firmware." if name=="serial_bad_request" else f"Fallo de comunicación ({name}).")
            if self.drive_armed:
                msg=event.get("packet",{})
                if name=="rx" and msg.get("i")==14:
                    if msg.get("o")==ACK:
                        self.drive_last_ack=time.monotonic()
                        if msg.get("d")==[0,0] and not self.drive_confirmed:
                            self.drive_confirmed=True
                            self.drive_note.set("Teclado listo. Mantén W/S o flechas; suelta para parar.")
                        self.drive_ack_note.set(f"ACK rover · i=14 · s={msg.get('s')} · {msg.get('d')} (no mide giro)")
                    elif msg.get("o")==ERROR:
                        code=msg.get("e")
                        why={1:"Orden inválida",2:"Firmware sin control por teclado",6:"Falló escritura PWM/parada I²C",7:"PCA sin inicializar",8:"Sesión vencida: vuelve a activar teclado",9:"Obstáculo detectado por el LiDAR de la Raspberry Pi"}.get(code,"Error remoto")
                        self.drive_ack_note.set(f"ERROR rover i=14 · e={code}: {why}")
                        self.disarm_drive("Rover rechazó movimiento; parada solicitada.")
                if name in ("drive_error","drive_timeout","serial_bad_request","encode_error","transport_error","disconnected","boot_reset","radio_restarting") and self.drive_armed:
                    self.drive_ack_note.set(f"{name}: no se confirmó la orden de teclado")
                    self.disarm_drive("Fallo de comunicación; parada solicitada. Comprueba el rover.")
            if not self.drive_armed and name=="rx" and event.get("packet",{}).get("i")==14:
                msg=event["packet"]
                if msg.get("o")==ACK and msg.get("d")==[0,0]:
                    self.drive_ack_note.set("ACK de orden 0/0 recibido (no confirma detención física)")
            if name == "connected": self.connection.set("SIMULACIÓN · sin hardware" if event.get("port") == "SIMULACIÓN" else "USB: "+event.get("port", ""))
            elif name == "disconnected":
                self.worker = None
                self.ina_auto.set(False)
                self.connection.set("Puerto desconectado")
            text = human_event(event)
            if text: self.append(self.log, datetime.datetime.now().strftime("%H:%M:%S   ")+text)
            if name != "stats": self.append(self.packet_view, json.dumps(event, ensure_ascii=False))
        if reading_ina and not self.model.busy:
            self.next_ina_refresh = time.monotonic() + INA_REFRESH_PAUSE
        if changed: self.render()
        self.drive_tick()
        self.auto_tick()
        self.maybe_refresh_ina()
        self.root.after(60, self.poll)

    def close(self):
        self.disarm_drive("Cierre; parada solicitada.")
        if self.worker: self.worker.stop()
        self.root.destroy()


if __name__ == "__main__":
    root = tk.Tk(); Dashboard(root); root.mainloop()


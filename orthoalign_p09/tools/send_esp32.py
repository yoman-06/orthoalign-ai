"""Pont USB OrthoAlign. Simulation par défaut. Aucun armement automatique."""
import argparse
import json
import math
from pathlib import Path
import re
import sys
import time

ROOT = Path(__file__).resolve().parents[1]
AXES = ("X_m","Y_m","Z_m","roll_rad","pitch_rad","yaw_rad")
LIMITS = ((-8.2,11.3),(-18.4,18.4),(-17.6,23.6),(-17.1,17.1),(-7.9,11.3),(-8.1,8.1))

def need(ok, message):
    if not ok:
        raise ValueError(message)

def num(v):
    need(type(v) in (int,float) and math.isfinite(v), "Nombre invalide")
    return float(v)

def unique(items):
    obj = dict(items)
    need(len(obj)==len(items), "Clé JSON dupliquée")
    return obj

def load(p):
    raw = p.read_text(encoding="utf8")
    try:
        return json.loads(raw, object_pairs_hook=unique, parse_constant=lambda s:num(None))
    except json.JSONDecodeError:
        if p.suffix != ".yaml":
            raise
        import yaml
        return yaml.safe_load(raw)

def boot():
    return Path("/proc/sys/kernel/random/boot_id").read_text().strip()

def safe_tree(obj):
    if isinstance(obj, dict):
        for k,v in obj.items():
            if k in ("admissible","physical_emission_allowed","feasible","accepted","valid","motion_enabled"):
                need(v is True, "Refus M4 : "+k)
            if k in ("HOLD","TYPE_INVALID","rejected") and v:
                raise ValueError("Refus "+k)
            safe_tree(v)
    elif isinstance(obj,list):
        for v in obj:
            safe_tree(v)
    elif isinstance(obj,str):
        need(not re.search(r'(?<![A-Z0-9])(HOLD|TYPE_INVALID|INVALID_PAIR|REJECTED|FRACTURE_MISMATCH|DENIED|UNSAFE|MOTION_ENABLED\s*=\s*FALSE)(?![A-Z0-9])',obj.upper()), "Refus M4 : "+obj[:100])
    elif isinstance(obj,float):
        num(obj)

def fmt(v):
    return f"{v:.6f}".rstrip("0").rstrip(".") if abs(v)>=0.0000005 else "0"

def pose(t):
    p=t["firmware_pose"]
    vals=[num(p[k])*1000 if i<3 else math.degrees(num(p[k])) for i,k in enumerate(AXES)]
    need(all(lo<=x<=hi for x,(lo,hi) in zip(vals,LIMITS)), "Limite firmware")
    return vals

def translate(doc, maximum, current=None, execute=False):
    need(isinstance(doc,dict), "Document invalide")
    # Une proposition admissible hors ligne peut seulement être visualisée.
    need(doc.get("source") in ("REAL","SYN"),"Source inconnue")
    need(doc.get("status")!="APPROVED" or doc.get("physical_emission_allowed") is True, "Refus d'émission M4")
    safe_tree({k:v for k,v in doc.items() if k!="physical_emission_allowed"})
    need(doc.get("admissible") is True and doc.get("status") in ("PROPOSAL","OK","APPROVED","SYN"),"Refus M4")
    need(doc.get("frame")=="B" and doc.get("units")==["m","rad"],"Repère ou unités inconnus")
    need(type(doc.get("physical_emission_allowed")) is bool, "Autorisation absente")
    if execute:
        need(doc["physical_emission_allowed"] and doc.get("source")=="REAL" and doc["status"]=="APPROVED","Émission physique interdite")
        need(doc.get("schema_version")=="1.1" and doc["boot_id"]==boot(),"Version ou redémarrage Jetson")
        now=time.monotonic_ns()
        need(type(doc["expires_ns"]) is int and 0<doc["expires_ns"]-now<=2_000_000_000,"Commande expirée ou horloge incohérente")
    op=doc["action"]
    t=doc["target"]
    need(isinstance(t,dict),"Cible absente")
    need(op in ("P11","POSE","ALIGN","CARRIAGE_X","S7_MM","S7_US"),"Action interdite")
    if op=="S7_US":
        u=t["us"]
        need(type(u) is int and 950<=u<=1500,"PWM hors limites")
        return f"S7_US {u}"
    args=[]
    if op in ("CARRIAGE_X","S7_MM","ALIGN"):
        if "delta_X_B_m" in t:
            need(current is not None,"Position S7 requise pour un delta : --s7-current-mm")
            x=num(current)+1000*num(t["delta_X_B_m"])
            if "s7_mm" in t:
                need(abs(x-num(t["s7_mm"]))<1e-5,"Delta incohérent")
        else:
            x=num(t["s7_mm"])
        need(0<=x<=maximum,"Limite S7")
        args.append(fmt(x))
    if op in ("P11","POSE","ALIGN"):
        args.extend(map(fmt,pose(t)))
    return " ".join([{"P11":"POSE","CARRIAGE_X":"S7_MM"}.get(op,op)]+args)

def settings(root):
    car=load(root/"config/carriage.yaml")
    maximum=num(car["CARRIAGE_MAX_MM"])
    need(maximum>0 and car["Z"]["enabled"] is False and car["X"]["channel"]==6,"Configuration chariot")
    return car,maximum

def permit(root,doc):
    car,mx=settings(root)
    lim=load(root/"config/limits.yaml")
    need(lim["motion_enabled"] is True,"Mouvements désactivés")
    real=car["real"]
    need(real["S7_channel_verified"] is True and real["course_verified"] is True,"S7 non validé")
    need(abs(num(real["x_max_m"])*1000-mx)<1e-5 and real["x_min_m"]==0,"Course incohérente")
    rig=load(root/"calibration/rig.yaml")
    need(rig["status"]=="VALIDATED" and rig["source"]=="REAL" and rig["calibration_id"]==doc["calibration_id"],"Rig non validé ou modifié")
    cfg=lim["real"]["commissioned_control_envelope"]
    need(cfg["p08_checked"] is True and cfg["firmware_axes_checked"] is True and cfg["path_checked"] is True,"Enveloppe non validée")
    need(lim["real"]["physical_channel_order"]=={f"S{i}":i for i in range(6)} or
         lim["real"]["physical_channel_order"]==dict({f"S{i}":i for i in range(6)},S7=6),"Ordre des canaux")
    need(doc["action"] in ("P11","CARRIAGE_X","ALIGN"),"Mode de test réservé au moniteur")
    need(isinstance(real["S7_us_to_x_table_both_directions"],dict) and
         all(real["S7_us_to_x_table_both_directions"].get(k) for k in ("advance","return")),"Table S7 manquante")
    if doc["action"] in ("P11","ALIGN"):
        for x,k in zip(pose(doc["target"]),("x_mm","y_mm","z_mm","rx_deg","ry_deg","rz_deg")):
            lo,hi=cfg[k]
            need(num(lo)<=x<=num(hi),"Hors enveloppe "+k)
    if doc["action"]=="ALIGN":
        need(cfg.get("combined_checked") is True,"ALIGN non qualifié")
    return mx

def exchange(link,line,timeout):
    print("TX >",line,flush=True)
    data=(line+"\n").encode("ascii")
    need(link.write(data)==len(data),"Écriture incomplète")
    deadline=time.monotonic()+timeout
    buf=bytearray()
    while time.monotonic()<deadline:
        b=link.read(1)
        if not b:
            continue
        if b==b"\n":
            s=buf.decode("ascii",errors="replace").strip()
            buf.clear()
            if not s:
                continue
            print("RX <",s,flush=True)
            need(not s.startswith("ERR"),s)
            return s
        buf+=b
        need(len(buf)<256,"Réponse trop longue")
    raise TimeoutError("Pas de réponse pour "+line.split()[0])

def transact(link,line,timeout,check):
    need(exchange(link,"PING",min(2,timeout))=="PONG","PING incorrect")
    state=exchange(link,"ETAT",min(2,timeout)).split()
    need(len(state)==5 and state[:3]==["STATE","1","0"],"ESP32 non armé ou occupé")
    check(int(state[3]),float(state[4]))
    op=line.split()[0]
    try:
        answer=exchange(link,line,timeout)
        if op=="S7_MM":
            need(answer.startswith("OK S7_MM ") and abs(float(answer[9:])-float(line.split()[1]))<1e-6,"ACK S7 incorrect")
        elif op=="S7_US":
            need(answer=="OK "+line,"ACK PWM incorrect")
        else:
            need(answer=="OK "+op,"ACK incorrect")
    except (Exception,KeyboardInterrupt):
        try:
            exchange(link,"STOP",1.0)
        except (Exception,KeyboardInterrupt):
            print("STOP non confirmé. Vérifier l’arrêt physique.",file=sys.stderr)
        raise

def main():
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--command",required=True,type=Path)
    parser.add_argument("--port",default="/dev/ttyUSB0")
    parser.add_argument("--timeout",type=float,default=12.0)
    parser.add_argument("--s7-current-mm",type=float,help="Origine d’un delta hors ligne")
    mode=parser.add_mutually_exclusive_group()
    mode.add_argument("--execute",action="store_true")
    mode.add_argument("--dry-run",action="store_true")
    a=parser.parse_args()
    need(0<num(a.timeout)<=60,"Timeout invalide")
    doc=load(a.command)
    _,mx=settings(ROOT)
    x=doc.get("s7_current_mm",a.s7_current_mm)
    if x is not None:
        need(0<=num(x)<=mx,"Origine S7 invalide")
    line=translate(doc,mx,x,a.execute)
    print("Commande :",line)
    if not a.execute:
        print("Simulation uniquement. Port fermé.")
        return
    need(a.command.name=="command.json","Seul command.json est exécutable")
    need("s7_current_mm" in doc and x is not None,"Position initiale S7 absente")
    permit(ROOT,doc)
    result=a.command.with_name("result.json")
    def validate():
        r=load(result)
        proposal=load(a.command.with_name("proposal_offline.json"))
        need(proposal.get("status")=="PROPOSAL" and proposal.get("admissible") is True,"Proposition M4 rejetée")
        need(all(k in proposal and proposal[k]==doc[k] for k in ("pair_id","calibration_id","sequence","action","source","frame","target","units","expires_ns","admissible","reason","advisory")), "Discordance avec la proposition M4")
        safe_tree({k:v for k,v in proposal.items() if k!="physical_emission_allowed"})
        safe_tree(r)
        need(r["status"]=="OK" and r["source"]=="REAL" and r["refined_by"]=="M3T","Résultat M4 refusé")
        need(all(doc[k]==r[k] for k in ("pair_id","calibration_id")),"Mauvaise paire")
        need(doc==load(a.command) and mx==permit(ROOT,doc),"Commande ou paramètres modifiés")
        need(translate(doc,mx,x,True)==line,"Consigne modifiée")
    validate()
    if input("Exécuter sur "+a.port+" ? [y/N] ").strip().lower()!="y":
        print("Annulé")
        return
    import serial
    validate()
    def check(us,maximum):
        need(abs(maximum-mx)<1e-5 and abs(us-(1500-550*x/mx))<=1,"Course ou position S7 différente")
        validate()
        with a.command.with_suffix(".sent").open("x") as f:
            f.write(line+"\n")
    with serial.Serial(port=None,baudrate=115200,timeout=.05,write_timeout=.5,exclusive=True) as link:
        link.dtr=False
        link.rts=False
        link.port=a.port
        link.open()
        link.reset_input_buffer()
        transact(link,line,a.timeout,check)

if __name__=="__main__":
    try:
        main()
    except (Exception,KeyboardInterrupt) as e:
        print("REFUS :",str(e) or type(e).__name__,file=sys.stderr)
        sys.exit(2)

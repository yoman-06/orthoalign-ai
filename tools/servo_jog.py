#!/usr/bin/env python3
"""servo_jog - test manuel des servos ORTHOALIGN, un servo a la fois.

But : faire bouger chaque servo independamment, en largeur d'impulsion (us),
sans passer par l'IK ni par la pose du modele. Sert a verifier le cablage,
le sens de rotation, les butees et l'amplitude de chaque axe avant que le
modele de ton collegue n'arrive.

Trois facons de piloter le materiel :

  --port /dev/ttyUSB0   en direct sur le port serie de l'ESP32
                        (le pont ROS doit etre arrete : un seul programme
                        peut ouvrir le port a la fois)
  --ros                 via le noeud hexapod_bridge_cpp deja lance
                        (/hexapod/servo_raw + /esp32/home)
  --dry-run             aucune sortie materielle, on affiche seulement
                        ce qui serait envoye (utile sans banc)

Regles de securite appliquees par l'outil ET par le firmware :
  - chaque servo est borne a [us45, us135] de sa calibration ;
  - une commande hors plage est ramenee dans la plage (avec un avertissement) ;
  - STOP fige la carte : plus aucun mouvement jusqu'a un HOME explicite.

Exemples :
  python3 tools/servo_jog.py --port /dev/ttyUSB0
  python3 tools/servo_jog.py --port /dev/ttyUSB0 status
  python3 tools/servo_jog.py --port /dev/ttyUSB0 goto 2 1600
  python3 tools/servo_jog.py --port /dev/ttyUSB0 sweep 2
  python3 tools/servo_jog.py --ros identify
"""

from __future__ import annotations

import argparse
import os
import select
import sys
import termios
import threading
import time
from typing import List, NamedTuple, Optional


class Calib(NamedTuple):
    name: str
    lo: int      # impulsion mini (us45 ou us135, le plus petit)
    hi: int      # impulsion maxi
    home: int    # position de repos
    sign: int    # sens de rotation, +1 / -1

    def clamp(self, us: int) -> int:
        return max(self.lo, min(self.hi, us))


# Repli si l'ESP32 ne repond pas a CAL (ou en mode --ros).
# Doit rester identique a calibs[] dans esp32_firmware/src/main.cpp.
DEFAULT_CALIB = [
    Calib("S0", 1021, 2124, 1757, -1),
    Calib("S1", 1100, 2192, 1464, 1),
    Calib("S2", 962, 2051, 1688, -1),
    Calib("S3", 1123, 2192, 1480, 1),
    Calib("S4", 1001, 2100, 1734, -1),
    Calib("S5", 1001, 2148, 1384, 1),
]


class HaltedError(RuntimeError):
    """Le firmware est en STOP : il refuse de bouger jusqu'a un HOME."""


# --------------------------------------------------------------------------
# Liens vers le materiel
# --------------------------------------------------------------------------
class Link:
    """Interface minimale : on ne demande jamais une pose, seulement des us."""

    kind = "?"

    def set(self, ch: int, us: int) -> None:
        raise NotImplementedError

    def poll_errors(self, wait: float = 0.0) -> None:
        """Consomme les reponses de l'ESP32 et leve si elle a signale une erreur."""

    def home_all(self) -> None:
        raise NotImplementedError

    def home_one(self, ch: int, us: int) -> None:
        raise NotImplementedError

    def stop(self) -> None:
        raise NotImplementedError

    def cal(self) -> Optional[List[Calib]]:
        return None

    def where(self) -> Optional[List[int]]:
        return None

    def close(self) -> None:
        pass


class DryLink(Link):
    """Mode sans materiel : on ne fait qu'afficher."""

    kind = "dry"

    def set(self, ch: int, us: int) -> None:
        print(f"    (dry-run) SRV {ch} {us}")

    def home_all(self) -> None:
        print("    (dry-run) HOME")

    def home_one(self, ch: int, us: int) -> None:
        print(f"    (dry-run) HOME {ch}   # {us} us")

    def stop(self) -> None:
        print("    (dry-run) STOP")


class SerialLink(Link):
    kind = "serial"

    def __init__(self, port: str, baud: int = 115200, echo: bool = False):
        self.port = port
        self.echo = echo
        self._lines: List[str] = []
        self._lock = threading.Lock()
        self._closed = threading.Event()
        try:
            self._fd = os.open(port, os.O_RDWR | os.O_NOCTTY)
        except OSError as exc:
            raise SystemExit(
                f"impossible d'ouvrir {port} : {exc}\n"
                "  - le port est-il attache a WSL ?  usbipd attach --wsl --busid <n>\n"
                "  - ton utilisateur est-il dans le groupe dialout ?  groups"
            )
        self._configure(baud)
        threading.Thread(target=self._reader, daemon=True).start()

    # -- configuration termios (115200 8N1, raw, lecture avec timeout 100 ms)
    def _configure(self, baud: int) -> None:
        speeds = {9600: termios.B9600, 57600: termios.B57600, 115200: termios.B115200}
        if baud not in speeds:
            raise SystemExit(f"baud non supporte : {baud}")
        attr = termios.tcgetattr(self._fd)
        attr[0] &= ~(termios.IGNBRK | termios.BRKINT | termios.PARMRK | termios.ISTRIP
                     | termios.INLCR | termios.IGNCR | termios.ICRNL | termios.IXON)
        attr[1] &= ~termios.OPOST
        attr[2] &= ~(termios.CSIZE | termios.PARENB | termios.CSTOPB)
        attr[2] |= termios.CS8 | termios.CLOCAL | termios.CREAD
        attr[3] &= ~(termios.ECHO | termios.ECHONL | termios.ICANON
                     | termios.ISIG | termios.IEXTEN)
        attr[4] = speeds[baud]
        attr[5] = speeds[baud]
        attr[6][termios.VMIN] = 0
        attr[6][termios.VTIME] = 1
        termios.tcsetattr(self._fd, termios.TCSANOW, attr)

    def _reader(self) -> None:
        buf = b""
        while not self._closed.is_set():
            try:
                ready, _, _ = select.select([self._fd], [], [], 0.1)
            except (OSError, ValueError):
                break
            if not ready:
                continue
            try:
                data = os.read(self._fd, 4096)
            except OSError:
                break
            if not data:
                continue
            buf += data
            while b"\n" in buf:
                raw, buf = buf.split(b"\n", 1)
                line = raw.decode("ascii", errors="replace").strip()
                if not line:
                    continue
                if self.echo:
                    print(f"    [esp32] {line}", flush=True)
                with self._lock:
                    self._lines.append(line)

    def _write(self, line: str) -> None:
        try:
            os.write(self._fd, (line + "\n").encode("ascii"))
        except OSError as exc:
            raise SystemExit(f"ecriture serie impossible : {exc}")

    def _take(self, timeout: float) -> List[str]:
        with self._lock:
            out, self._lines = self._lines, []
        if out or timeout <= 0:
            return out
        deadline = time.monotonic() + timeout
        while time.monotonic() < deadline:
            time.sleep(0.01)
            with self._lock:
                if self._lines:
                    out, self._lines = self._lines, []
                    return out
        return []

    def _collect(self, until_prefix: str, timeout: float) -> List[str]:
        out: List[str] = []
        deadline = time.monotonic() + timeout
        while time.monotonic() < deadline:
            out.extend(self._take(0.05))
            if any(l.startswith(until_prefix) for l in out):
                break
        return out

    # -- commandes
    def set(self, ch: int, us: int) -> None:
        # Ecriture seule : indispensable pour que le balayage tienne la cadence.
        self._write(f"SRV {ch} {us}")

    def poll_errors(self, wait: float = 0.0) -> None:
        for line in self._take(wait):
            if line.startswith("ERR HALTED"):
                raise HaltedError()
            if line.startswith("ERR"):
                raise RuntimeError(f"ESP32 : {line}")

    def home_all(self) -> None:
        self._write("HOME")
        self.poll_errors(0.4)

    def home_one(self, ch: int, us: int) -> None:
        self._write(f"HOME {ch}")
        self.poll_errors(0.3)

    def stop(self) -> None:
        self._write("STOP")
        self.poll_errors(0.2)

    def cal(self) -> Optional[List[Calib]]:
        self._take(0)
        self._write("CAL")
        found: List[Calib] = []
        for line in self._collect("CAL END", 1.0):
            parts = line.split()
            if len(parts) == 6 and parts[0] == "CAL":
                try:
                    found.append(Calib(f"S{parts[1]}", int(parts[2]), int(parts[3]),
                                       int(parts[4]), int(parts[5])))
                except ValueError:
                    continue
        return found or None

    def where(self) -> Optional[List[int]]:
        self._take(0)
        self._write("WHERE")
        for line in self._collect("WHERE", 0.6):
            parts = line.split()
            if len(parts) == 7 and parts[0] == "WHERE":
                try:
                    return [int(x) for x in parts[1:]]
                except ValueError:
                    continue
        return None

    def close(self) -> None:
        self._closed.set()
        try:
            os.close(self._fd)
        except OSError:
            pass


class RosLink(Link):
    """Passe par le pont C++ deja lance : /hexapod/servo_raw et /esp32/home."""

    kind = "ros"

    def __init__(self, timeout: float = 3.0):
        try:
            import rclpy
            from std_msgs.msg import Float64MultiArray
            from std_srvs.srv import Trigger
        except ImportError as exc:
            raise SystemExit(f"ROS 2 indisponible ({exc}).\n"
                             "  source /opt/ros/jazzy/setup.bash")
        self._rclpy = rclpy
        self._msg_type = Float64MultiArray
        self._trigger = Trigger
        self._closed = threading.Event()
        try:
            rclpy.init()
        except RuntimeError as exc:
            raise SystemExit(f"impossible d'initialiser ROS 2 : {exc}\n"
                             "  verifie les droits sur ~/.ros/log et que ROS_DOMAIN_ID est libre.")
        self._node = rclpy.create_node("servo_jog")
        self._pub = self._node.create_publisher(Float64MultiArray, "/hexapod/servo_raw", 10)
        self._home_cli = self._node.create_client(Trigger, "/esp32/home")
        self._stop_cli = self._node.create_client(Trigger, "/esp32/stop")
        threading.Thread(target=self._spin, daemon=True).start()
        time.sleep(0.2)
        if not self._home_cli.wait_for_service(timeout_sec=timeout):
            print("  ! service /esp32/home absent : le pont hexapod_bridge_cpp est-il lance ?",
                  file=sys.stderr)

    def _spin(self) -> None:
        while not self._closed.is_set():
            try:
                self._rclpy.spin_once(self._node, timeout_sec=0.05)
            except Exception:
                break

    def set(self, ch: int, us: int) -> None:
        self._pub.publish(self._msg_type(data=[float(ch), float(us)]))

    def _call(self, client) -> None:
        if not client.service_is_ready():
            client.wait_for_service(timeout_sec=2.0)
        fut = client.call_async(self._trigger.Request())
        deadline = time.monotonic() + 2.0
        while not fut.done() and time.monotonic() < deadline:
            time.sleep(0.02)

    def home_all(self) -> None:
        self._call(self._home_cli)

    def home_one(self, ch: int, us: int) -> None:
        self.set(ch, us)

    def stop(self) -> None:
        self._call(self._stop_cli)

    def close(self) -> None:
        self._closed.set()
        try:
            self._node.destroy_node()
            self._rclpy.shutdown()
        except Exception:
            pass


# --------------------------------------------------------------------------
# Le jog
# --------------------------------------------------------------------------
SELECTED = "<-"


class Jog:
    def __init__(self, link: Link, calibs: List[Calib]):
        self.link = link
        self.calibs = calibs
        self.pos: List[Optional[int]] = [c.home for c in calibs]
        self.sel = 0

    # -- etat
    def refresh(self) -> None:
        where = self.link.where()
        if where and len(where) == len(self.calibs):
            self.pos = list(where)

    def show(self) -> None:
        print()
        print(f"  {'servo':<6}{'plage (us)':<18}{'home':>6}{'position':>10}{'ecart':>8}")
        print(f"  {'-' * 6}{'-' * 18}{'-' * 6}{'-' * 10}{'-' * 8}")
        for i, c in enumerate(self.calibs):
            p = self.pos[i]
            text = "?" if p is None else str(p)
            delta = "" if p is None else f"{p - c.home:+d}"
            mark = SELECTED if i == self.sel else ""
            print(f"  {c.name:<6}{f'{c.lo} .. {c.hi}':<18}{c.home:>6}{text:>10}{delta:>8}  {mark}")
        print()

    # -- mouvement
    def set(self, ch: int, us: int) -> None:
        c = self.calibs[ch]
        applied = c.clamp(us)
        if applied != us:
            print(f"  ! {c.name} : {us} us hors plage [{c.lo}, {c.hi}] -> ramene a {applied} us")
        before = self.pos[ch]
        try:
            self.link.set(ch, applied)
            self.link.poll_errors(0.15)
        except HaltedError:
            print("  ! la carte est en STOP : envoie d'abord 'home' pour la re-armer")
            return
        self.pos[ch] = applied
        delta = "" if before is None else f"  ({applied - before:+d})"
        print(f"  {c.name}  {before if before is not None else '?'} -> {applied} us{delta}")

    def home(self, ch: Optional[int] = None) -> None:
        if ch is None:
            self.link.home_all()
            self.pos = [c.home for c in self.calibs]
            print("  tous les servos a home")
        else:
            c = self.calibs[ch]
            try:
                self.link.home_one(ch, c.home)
            except RuntimeError:
                # Firmware sans la commande 'HOME n' : on y va par une impulsion.
                self.link.set(ch, c.home)
                self.link.poll_errors(0.15)
            self.pos[ch] = c.home
            print(f"  {c.name} a home ({c.home} us)")

    def sweep(self, ch: int, step: int = 5, dwell: float = 0.03, full: bool = False) -> None:
        c = self.calibs[ch]
        if full:
            lo, hi = c.lo, c.hi
        else:
            # Par defaut on reste a 80 % du plus petit debattement autour du home :
            # assez pour voir l'axe travailler, sans aller taper les butees.
            span = int(min(c.home - c.lo, c.hi - c.home) * 0.8)
            lo, hi = c.home - span, c.home + span
        start = self.pos[ch] if self.pos[ch] is not None else c.home
        print(f"  balayage {c.name} : {start} -> {hi} -> {lo} -> {c.home} us "
              f"(pas {step} us, {dwell * 1000:.0f} ms)")
        if full:
            print("  plage complete de calibration demandee (--full) : c'est la limite mecanique.")
        print("  Ctrl+C pour interrompre (le servo reste ou il est).")
        seen_lo = seen_hi = None
        steps_done = 0
        try:
            for target in (hi, lo, c.home):
                value = float(self.pos[ch])
                count = max(1, int(abs(target - value) // step))
                inc = (target - value) / count
                for _ in range(count):
                    value += inc
                    applied = c.clamp(int(round(value)))
                    self.link.set(ch, applied)
                    self.pos[ch] = applied
                    steps_done += 1
                    seen_lo = applied if seen_lo is None else min(seen_lo, applied)
                    seen_hi = applied if seen_hi is None else max(seen_hi, applied)
                    print(f"\r    {c.name}  {applied:4d} us   ", end="", flush=True)
                    time.sleep(dwell)
            print()
            print(f"  {c.name} : course {seen_lo} .. {seen_hi} us, {steps_done} pas")
            print(f"  {c.name} revenu a home ({c.home} us)")
        except KeyboardInterrupt:
            print()
            print(f"  interrompu : {c.name} reste a {self.pos[ch]} us")

    def identify(self, nudge: int = 40, hold: float = 0.6) -> None:
        print("  identification : chaque servo bouge de quelques us, l'un apres l'autre.")
        print("  Note quel axe bouge, dans quel sens, et si le mouvement est fluide.")
        for i, c in enumerate(self.calibs):
            base = c.home
            direction = nudge if base + nudge <= c.hi else -nudge
            target = c.clamp(base + direction)
            print(f"    {c.name} : {base} -> {target} -> {base} us", end="", flush=True)
            self.link.set(i, target)
            self.pos[i] = target
            time.sleep(hold)
            self.link.set(i, base)
            self.pos[i] = base
            time.sleep(hold / 2)
            print("  ok")
        print("  fin de l'identification")

    # -- REPL
    def handle(self, line: str) -> bool:
        parts = line.split()
        cmd = parts[0].lower()
        args = parts[1:]

        def arg_int(index: int, default: int) -> int:
            return int(args[index]) if len(args) > index else default

        if cmd in ("q", "quit", "exit"):
            return False
        if cmd in ("help", "?"):
            print(HELP)
        elif cmd in ("l", "list", "status"):
            self.show()
        elif cmd in ("sel", "select"):
            if args:
                idx = int(args[0])
                if 0 <= idx < len(self.calibs):
                    self.sel = idx
                else:
                    print(f"  indice invalide (0..{len(self.calibs) - 1})")
                    return True
            print(f"  servo selectionne : {self.calibs[self.sel].name}")
        elif cmd[0] in "+-" and (cmd[1:].isdigit() or not cmd[1:]):
            # Accepte "+", "+50" et "+ 50" : deplacement relatif du servo selectionne.
            step = int(cmd[1:]) if cmd[1:] else arg_int(0, 25)
            base = self.pos[self.sel] if self.pos[self.sel] is not None else self.calibs[self.sel].home
            self.set(self.sel, base + step if cmd[0] == "+" else base - step)
        elif cmd in ("g", "goto"):
            if len(args) >= 2:
                self.set(int(args[0]), int(args[1]))
            else:
                print("  usage : goto <servo 0-5> <us>")
        elif cmd in ("home", "h"):
            self.home(int(args[0]) if args else None)
        elif cmd == "sweep":
            ch = int(args[0]) if args and args[0].isdigit() else self.sel
            self.sweep(ch, full="full" in args)
        elif cmd in ("id", "identify"):
            self.identify()
        elif cmd in ("where", "w"):
            where = self.link.where()
            if where:
                self.pos = list(where)
                print("  " + "  ".join(f"{c.name}={u}" for c, u in zip(self.calibs, where)))
            else:
                print("  pas de retour WHERE (mode ROS : etat suivi localement)")
        elif cmd == "stop":
            self.link.stop()
            print("  STOP : carte figee, tout mouvement est refuse jusqu'a 'home'")
        else:
            try:
                self.set(self.sel, int(cmd))
            except ValueError:
                print(f"  commande inconnue : {cmd!r} (tape 'help')")
        return True

    def repl(self) -> None:
        self.show()
        print("  tape 'help' pour les commandes, 'q' pour quitter.")
        while True:
            try:
                raw = input("servo_jog> ").strip()
            except (EOFError, KeyboardInterrupt):
                print()
                break
            if not raw:
                continue
            try:
                if not self.handle(raw):
                    break
            except (ValueError, RuntimeError) as exc:
                print(f"  erreur : {exc}")
        self.link.close()


HELP = """\
  list                tableau des 6 servos (plage, home, position)
  sel <n>             selectionne le servo n (0..5)
  <us>                position absolue du servo selectionne, ex: 1600
  + [us] / - [us]     avance / recule de us (defaut 25)
  goto <n> <us>       position absolue d'un servo precis
  home [n]            home de tous les servos, ou du servo n
  sweep [n] [full]    balayage lent du servo n (80 % du debattement,
                      ou 'full' pour toute la plage de calibration)
  identify            fait bouger chaque servo l'un apres l'autre
  where               relit les impulsions courantes (mode serie)
  stop                fige la carte (plus aucun mouvement)
  q                   quitter
"""


# --------------------------------------------------------------------------
def build_link(args) -> Link:
    if args.dry_run:
        return DryLink()
    if args.ros:
        return RosLink()
    return SerialLink(args.port, args.baud, echo=args.echo)


def main(argv: Optional[List[str]] = None) -> int:
    parser = argparse.ArgumentParser(
        description="Test manuel des 6 servos, un par un, en microsecondes.")
    parser.add_argument("--port", default="/dev/ttyUSB0", help="port serie de l'ESP32")
    parser.add_argument("--baud", type=int, default=115200)
    parser.add_argument("--ros", action="store_true",
                        help="passer par le pont ROS au lieu du port serie")
    parser.add_argument("--dry-run", action="store_true", help="ne rien envoyer")
    parser.add_argument("--echo", action="store_true",
                        help="afficher toutes les lignes de l'ESP32")
    parser.add_argument("--yes", action="store_true", help="ne pas demander de confirmation")
    sub = parser.add_subparsers(dest="cmd")

    sub.add_parser("status", help="affiche l'etat des servos")
    p_home = sub.add_parser("home", help="home global ou d'un servo")
    p_home.add_argument("servo", nargs="?", type=int)
    p_goto = sub.add_parser("goto", help="position absolue d'un servo")
    p_goto.add_argument("servo", type=int)
    p_goto.add_argument("us", type=int)
    p_nudge = sub.add_parser("nudge", help="decalage relatif d'un servo")
    p_nudge.add_argument("servo", type=int)
    p_nudge.add_argument("delta", type=int, help="+50 ou -50")
    p_sweep = sub.add_parser("sweep", help="balayage complet d'un servo")
    p_sweep.add_argument("servo", type=int)
    p_sweep.add_argument("--step", type=int, default=5)
    p_sweep.add_argument("--dwell", type=float, default=0.03)
    p_sweep.add_argument("--full", action="store_true",
                         help="balayer toute la plage de calibration (butees)")
    p_id = sub.add_parser("identify", help="bouge chaque servo l'un apres l'autre")
    p_id.add_argument("--nudge", type=int, default=40)
    sub.add_parser("stop", help="fige la carte")

    args = parser.parse_args(argv)

    if args.cmd in ("sweep", "identify") and not args.yes and not args.dry_run:
        print("Attention : le mecanisme va bouger. Degage le banc.")
        try:
            input("Entree pour continuer (Ctrl+C pour annuler) ")
        except KeyboardInterrupt:
            print("\nannule.")
            return 130

    link = build_link(args)

    calibs = link.cal()
    if calibs:
        print(f"  calibration lue sur l'ESP32 ({len(calibs)} servos)")
    else:
        calibs = DEFAULT_CALIB
        if link.kind == "serial":
            print("  ! pas de reponse a CAL : calibration par defaut utilisee")

    jog = Jog(link, calibs)
    jog.refresh()

    try:
        if args.cmd is None:
            jog.repl()
            return 0
        if args.cmd == "status":
            jog.show()
        elif args.cmd == "home":
            jog.home(args.servo)
        elif args.cmd == "goto":
            jog.set(args.servo, args.us)
        elif args.cmd == "nudge":
            base = jog.pos[args.servo]
            if base is None:
                base = calibs[args.servo].home
            jog.set(args.servo, base + args.delta)
        elif args.cmd == "sweep":
            jog.sweep(args.servo, args.step, args.dwell, args.full)
        elif args.cmd == "identify":
            jog.identify(args.nudge)
        elif args.cmd == "stop":
            link.stop()
            print("  STOP : carte figee")
    finally:
        link.close()
    return 0


if __name__ == "__main__":
    sys.exit(main())

"""Interface locale, un appui = une mesure ou un diagnostic sans liaison moteur."""
import queue
import subprocess
import sys
import threading
import tkinter as tk
from pathlib import Path
from tkinter import ttk

ROOT = Path(__file__).resolve().parent
modes = {
    'Démo • masques Blender': ['--example','demo'],
    'Démo • classes incompatibles': ['--example','mismatch'],
    'Démo • modèle YOLO installé': ['--example','demo','--yolo'],
    'Deux C920 • mesure unique': ['--live'],
}
events = queue.Queue()


def run(options):
    try:
        with subprocess.Popen([sys.executable, '-u', 'start.py', *options], cwd=ROOT,
                              stdout=subprocess.PIPE, stderr=subprocess.STDOUT, text=True) as proc:
            for line in proc.stdout:
                events.put(line)
            events.put('Cycle terminé.\n' if proc.wait()==0 else 'Essai interrompu. Vérifier le message ci-dessus.\n')
    except OSError as exc:
        events.put(str(exc))
    finally:
        events.put(None)


def update():
    while not events.empty():
        line = events.get_nowait()
        if line is None:
            start.configure(state='normal')
            return
        output.insert('end', line)
        output.see('end')
    window.after(150, update)


def launch():
    start.configure(state='disabled')
    output.delete('1.0','end')
    threading.Thread(target=run,args=(modes[choice.get()],),daemon=True).start()
    update()


if __name__=='__main__':
    window = tk.Tk()
    window.title('OrthoAlign | Diagnostic')
    window.geometry('780x440')
    bar=ttk.Frame(window,padding=16)
    bar.pack(fill='x')
    ttk.Label(bar,text='OrthoAlign',font=('Sans',17,'bold')).pack(side='left')
    ttk.Label(bar,text='Moteurs désactivés').pack(side='right')
    row=ttk.Frame(window,padding=(16,0))
    row.pack(fill='x')
    choice=ttk.Combobox(row,values=list(modes),state='readonly',width=42)
    choice.current(0)
    choice.pack(side='left')
    start=ttk.Button(row,text='Start',command=launch)
    start.pack(side='right')
    output=tk.Text(window,wrap='word',padx=12,pady=12)
    output.pack(fill='both',expand=True,padx=16,pady=16)
    window.mainloop()

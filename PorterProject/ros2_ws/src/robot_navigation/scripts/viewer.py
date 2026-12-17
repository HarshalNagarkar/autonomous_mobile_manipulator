"""Small read-only SLAM display. Closing it does not stop Gazebo."""
import tkinter as tk
import json,base64,math
from pathlib import Path
root=tk.Tk()
root.title("Porter  •  SLAM")
root.geometry("294x386-12+48")
root.resizable(False,False)
root.attributes("-topmost",True)
bg='#132637'
root.configure(bg=bg)
tk.Label(root,text='SLAM   /   LIVE MAP',fg='#b8d9ea',bg=bg,font=('Sans',10,'bold')).pack(pady=(10,4))
view=tk.Canvas(root,bg=bg,width=282,height=267,highlightthickness=0)
view.pack()
line=tk.Label(root,text='Waiting for LiDAR…',fg='white',bg=bg,font=('Sans',10,'bold'),wraplength=276)
line.pack(pady=5)
footer=tk.Frame(root,bg=bg)
footer.pack(side='bottom',pady=6)
for color,text in [('#69c3ff','●  Travelled'),('#ffb757','┄  Nav2 plan'),('#8bf4e7','▲  Robot')]:
    tk.Label(footer,text=text,fg=color,bg=bg,font=('Sans',9)).pack(side='left',padx=4)
last=None
def redraw():
    global last,img
    file=Path('../../run/display.json')
    try:
        mtime=file.stat().st_mtime_ns
        if last==mtime:return
        data=json.loads(file.read_text())
        last=mtime
        line.config(text=data['status'])
        view.delete('all')
        img=tk.PhotoImage(data=base64.b64decode(data['ppm']),format='PPM')
        view.create_image(141,133,image=img)
        def xy(x,y):return (141-img.width()/2+x,133-img.height()/2+y)
        for pts,c,dash in [(data['history'],'#166ac6',None),(data['path'],'#dc7100',(5,3))]:
            if len(pts)>1:view.create_line(*[xy(*p) for p in pts],fill=c,width=2,dash=dash)
        for text,(x,y) in zip('ABC',data['stations']):
            x,y=xy(x,y)
            view.create_oval(x-8,y-8,x+8,y+8,fill=bg,outline='white')
            view.create_text(x,y,text=text,fill='white',font=('Sans',9,'bold'))
        x,y=xy(*data['robot'])
        a=data['angle']
        view.create_polygon(*[(x+r*math.cos(a+t),y-r*math.sin(a+t)) for t,r in ((0,10),(2.44,7),(-2.44,7))],
                            fill='#14cbb5',outline=bg,width=2)
    except (FileNotFoundError,ValueError): pass
    finally:root.after(350,redraw)
redraw()
root.mainloop()

import numpy as np, math
from pathlib import Path

class RGBDDetector:
    def detect(self):
        self.tick(.35)
        im,depth=self.img,self.depth
        rgb=np.frombuffer(im.data,np.uint8).reshape(im.height,im.width,-1)[:,:,:3]
        if im.encoding.lower().startswith('bgr'): rgb=rgb[:,:,::-1]
        d=np.frombuffer(depth.data,'<f4').reshape(depth.height,depth.width)
        r,g,b=rgb.astype(float).transpose(2,0,1)
        mask=(r>95)&(g<.42*r)&(b<.42*r)&(d>.22)&(d<.82)
        v,u=np.where(mask)
        if len(u)<65: raise RuntimeError('RGB-D camera cannot identify the red cube at B')
        f=im.width/(2*math.tan(.625))
        front=float(np.median(d[mask]))
        cx=.28+front+.05
        # Use the front face only, so a visible side does not bias the center.
        u=u[abs(d[mask]-front)<.009]
        if not len(u):raise RuntimeError('No valid depth on the front of the cube')
        cy=-.18+((im.width-1)/2-np.median(u))*front/f
        Path('../../run/detection.ppm').write_bytes(f'P6\n{im.width} {im.height}\n255\n'.encode()+rgb.tobytes())
        self.note(f'RGB-D  •  red cube at ({cx:.3f}, {cy:.3f}) m in base frame')
        return cx,cy

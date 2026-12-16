"""Isolated execution of start.main; copy the original BGR pair before rectification."""
import sys
from pathlib import Path

def main():
    sys.path.insert(0,str(Path.cwd()))
    import start
    import cv2
    cap=start.cap
    class Tap:
        def __getattr__(self,k):
            return getattr(cap,k)
        def acquire_pair(self,*a,**kw):
            pair=cap.acquire_pair(*a,**kw)
            self.images={k:pair[k].image.copy() for k in ('top','side')}
            return pair
    tap=Tap()
    start.cap=tap
    original=start.capture
    def capture(run_id):
        p=original(run_id)
        for k,img in tap.images.items():
            if not cv2.imwrite(str(p.with_name(k+'_raw.png')),img):
                raise IOError('Écriture image brute impossible')
        return p
    start.capture=capture
    return start.main()

if __name__=='__main__':
    sys.exit(main())

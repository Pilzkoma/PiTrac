import glob, os, sys
import cv2, numpy as np
for rec in sys.argv[1:]:
    for cam in ("cam1", "cam2"):
        fs = sorted(glob.glob(os.path.join(rec, "raw", cam, "*.jpg")))
        imgs = [cv2.imread(f, 0).astype(np.float32) for f in fs[::5]]
        med = np.median(np.stack(imgs[len(imgs)//3:]), axis=0)
        b = cv2.GaussianBlur(med, (0, 0), 8)
        y, x = np.unravel_index(np.argmax(b[300:], axis=None), b[300:].shape); y += 300
        yy, xx = np.mgrid[:med.shape[0], :med.shape[1]]
        rr = np.hypot(yy - y, xx - x)
        ball, ring = rr < 15, (rr > 60) & (rr < 90)
        vals = [(np.median(i[ball]), np.median(i[ring]), i.mean()) for i in imgs]
        first = vals[0]; late = np.median(np.array(vals[len(vals)//3:]), axis=0)
        print("%-22s %s ball at %4d,%3d  first frame ball %5.1f ring %5.1f | flash frames ball %5.1f ring %5.1f mean %5.1f  ball-ring %+6.1f  (%d frames)"
              % (os.path.basename(rec), cam, x, y, first[0], first[1], late[0], late[1], late[2], late[0]-late[1], len(fs)))

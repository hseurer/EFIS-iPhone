# Same simulated flight as the ESP32 tests, but with a phone-like IMU: 100 Hz, only a 45 Hz analog filter,
# so engine vibration aliases into the data; GPS at 1 Hz.
import numpy as np
s=open('/home/claude/efis/sim/truth.py').read()
s=s.replace('ODR=224.2; OS=16','ODR=100.0; OS=36').replace('.0539*ODR/(FS/2)','45/(FS/2)')
ns={}; exec(s,ns); G,D=ns['G'],ns['D']
import sys; vib=float(sys.argv[1]) if len(sys.argv)>1 else 1.0; seed=int(sys.argv[2]) if len(sys.argv)>2 else 4
d=ns['flight'](seed,wind=(6,-8),vib=vib)
a=20*D; x=d['imu']; f,w=x[:,:3],x[:,3:]           # phone leaned back 20 degrees in its mount
def dev(b):
    r,u,o=b[:,1],-b[:,2],-b[:,0]                  # right, up, out of the screen (aft)
    return np.stack([r,np.cos(a)*u-np.sin(a)*o,np.sin(a)*u+np.cos(a)*o],1)
t=np.arange(len(x))/100.
np.hstack([t[:,None],dev(f),dev(w),d['roll'][:,None],d['pitch'][:,None],d['yaw'][:,None]]).astype('<f8').tofile('test/out/imu.f64')
tg=d['tg']; v=d['vg']; alt=60+np.cumsum(-v[:,2])*.1; la=45.5404+np.cumsum(v[:,0])*.1/111132; lo=-122.9498+np.cumsum(v[:,1])*.1/(111320*np.cos(45.54*D))
np.hstack([tg[:,None],la[:,None],lo[:,None],np.hypot(v[:,0],v[:,1])[:,None],(np.degrees(np.arctan2(v[:,1],v[:,0]))%360)[:,None],alt[:,None],v]).astype('<f8').tofile('test/out/gps.f64')

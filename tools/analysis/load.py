import numpy as np, pandas as pd
def load(fn):
    raw=open(fn,'rb').read(); i=raw.index(b'END\n')+4; hdr=raw[:i].decode()
    names=[l for l in hdr.split('\n') if l.startswith('fields:')][0][7:].split(',')
    nf=len(names)-2; rec=8+4*nf; n=(len(raw)-i)//rec
    a=np.frombuffer(raw[i:i+n*rec],dtype=np.uint8).reshape(n,rec)
    t=a[:,0:4].copy().view('<u4').ravel(); c=a[:,4:8].copy().view('<u4').ravel()
    f=a[:,8:].copy().view('<f4').reshape(n,nf)
    d=pd.DataFrame(f,columns=names[2:]); d.insert(0,'cycle',c); d.insert(0,'t_us',t)
    d['t']=(d.t_us-d.t_us.iloc[0])/1e6
    return d,hdr

def hip_deg_from_p(p):
    """Recover the AK60v3 servo-format angle (deg) from the old MIT-decoded p (rad)."""
    u = np.round((np.asarray(p, dtype=np.float64) + 12.5) * 65535.0 / 25.0).astype(np.int64) & 0xFFFF
    s = np.where(u >= 32768, u - 65536, u)
    return s * 0.1

def cur_A_from_i(i):
    u = np.round((np.asarray(i, dtype=np.float64) + 10.3) * 4095.0 / 20.6).astype(np.int64) & 0xFFFF
    s = np.where(u >= 32768, u - 65536, u)
    return s * 0.01

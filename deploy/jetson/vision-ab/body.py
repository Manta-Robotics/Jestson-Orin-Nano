import math
MOUNTS=((-0.184,-0.184,-67.6),(0.,0.,0.),(0.184,-0.184,67.6))
BASE=(.05921791,.06269198,.05921791)
def rotate(k,x,y):
    a,b,deg=MOUNTS[k];s=math.sin(math.radians(deg));c=math.cos(math.radians(deg))
    return a+c*x+s*y,b-s*x+c*y
def origin_dir(k,ang):
    # First raw eye is on the starboard side of the inverted rig.
    x0,y0=rotate(k,BASE[k]/2,0)
    theta=math.radians(MOUNTS[k][2])+ang
    return x0,y0,math.sin(theta),math.cos(theta)
def local_range(k,ang,r):
    x,y,u,v=origin_dir(k,ang)
    p=x*u+y*v
    q=r*r-(x*x+y*y-p*p)
    return math.sqrt(q)-p if q>0 else None
def locate(k,ang,d):
    if d is None or not math.isfinite(d) or d<=0:return None
    x,y,u,v=origin_dir(k,ang)
    x+=u*d;y+=v*d
    return dict(x=x,y=y,m=math.hypot(x,y),deg=math.degrees(math.atan2(x,y)),eye_m=d)
def bearing(k,cx,cy):
    # Angular lens approximation near the waterline. The original pinhole
    # inverse has a fold on the wide-angle edge. Keep a monotone extension.
    main=k==1
    C=634.548 if main else 656.768
    f=602.218 if main else 680.092
    u=(cx-C)/f
    v=(cy-(227.94 if main else 343.16))/f
    r=math.hypot(u,v)
    if main:
        # Low-order angular expansion of the original rectilinear distortion.
        a=.16;b=.08
    else:
        a=.28667;b=.174
    if r==0:return 0.
    theta=r*(1+a*r*r+b*r**4)
    pitch=-.12508 if main else 0.
    return math.atan2(u*math.sin(theta)/r,math.cos(theta)*math.cos(pitch)-v*math.sin(theta)/r*math.sin(pitch))
def predict(k,m,p,bias=0.):
    if not m:return
    u=m['u']
    zero=p[0]+p[1]*u+p[2]*u*u
    denom=m['d']-zero
    if not math.isfinite(denom) or denom<=0:return
    dist=m['g']*p[3]/denom
    if not .45<=dist<=6.5:return
    # Correct side rays only in the inward-looking overlap, taper the edges.
    a=m['angle']
    inward=math.degrees(a)*(1-k)
    weight=max(0.,min(1.,(inward+5)/15,(73-inward)/10)) if k!=1 else 0.
    return locate(k,a+math.radians(bias*weight),dist)

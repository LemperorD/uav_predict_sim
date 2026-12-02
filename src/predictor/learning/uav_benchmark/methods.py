"""Position-only IMM and VECTOR-inspired causal velocity GRU.

IMM uses common [p(3),v(3),a(3),yaw_rate] states. CT rotates horizontal
velocity, holds vertical velocity; no measured velocity or future information.
"""
import numpy as np
import torch
from torch import nn
from uav_hybrid.model import prepare


def transition(x, dt, mode):
    y=x.copy()
    if mode==0:
        y[...,:3]+=dt*x[...,3:6]; y[...,6:]=0
    elif mode==1:
        y[...,:3]+=dt*x[...,3:6]+.5*dt*dt*x[...,6:9]
        y[...,3:6]+=dt*x[...,6:9]; y[...,9]=0
    else:
        w=x[...,9]; z=w*dt
        a=dt*np.sinc(z/np.pi)
        b=dt*.5*z*np.sinc(z/(2*np.pi))**2
        vx,vy=x[...,3],x[...,4]
        y[...,0]+=a*vx-b*vy; y[...,1]+=b*vx+a*vy
        y[...,2]+=dt*x[...,5]
        y[...,3]=np.cos(z)*vx-np.sin(z)*vy
        y[...,4]=np.sin(z)*vx+np.cos(z)*vy
        y[...,6:9]=0
    return y


def imm_predict(history, step=.1, count=20, acceleration_noise=1., stay=.98):
    """Batched independent finite-window IMM; posterior modes frozen in forecast."""
    h=np.asarray(history,dtype=float)
    b=len(h); dt=.02; d=10
    x=np.zeros((b,3,d)); x[...,:3]=h[:,None,0,:3]
    cov=np.broadcast_to(np.diag([.0225]*3+[4]*3+[4]*3+[1]),(b,3,d,d)).copy()
    mu=np.full((b,3),1/3)
    trans=np.full((3,3),(1-stay)/2); np.fill_diagonal(trans,stay)
    q=np.diag([1e-6]*3+[.04*dt]*3+[acceleration_noise**2*dt]*3+[.2**2*dt])
    noise=np.eye(3)*.15**2
    for observation in h[:,1:,:3].transpose(1,0,2):
        prior=mu@trans
        weights=mu[:,:,None]*trans[None]/prior[:,None,:]
        mixed=np.einsum('bij,bid->bjd',weights,x)
        delta=x[:,:,None,:]-mixed[:,None,:,:]
        pc=np.einsum('bij,biuv->bjuv',weights,cov)+np.einsum('bij,bijk,bijl->bjkl',weights,delta,delta)
        for m in range(3):
            xm=mixed[:,m]; xp=transition(xm,dt,m)
            jac=np.empty((b,d,d)); eps=1e-5
            for j in range(d):
                dx=np.zeros(d); dx[j]=eps
                jac[...,j]=(transition(xm+dx,dt,m)-transition(xm-dx,dt,m))/(2*eps)
            pp=jac@pc[:,m]@jac.transpose(0,2,1)+q
            innovation=observation-xp[:,:3]
            s=pp[:,:3,:3]+noise
            gain=np.linalg.solve(s,pp[:,:3,:]).transpose(0,2,1)
            x[:,m]=xp+np.einsum('bij,bj->bi',gain,innovation)
            correction=np.broadcast_to(np.eye(d),(b,d,d)).copy(); correction[:,:,:3]-=gain
            cov[:,m]=correction@pp@correction.transpose(0,2,1)+gain@noise@gain.transpose(0,2,1)
            sign,logdet=np.linalg.slogdet(s)
            if (sign<=0).any(): raise FloatingPointError('IMM covariance not SPD')
            ll=-.5*(logdet+np.einsum('bi,bi->b',innovation,np.linalg.solve(s,innovation[...,None])[...,0])+3*np.log(2*np.pi))
            if m==0: loglike=np.empty((b,3))
            loglike[:,m]=ll
        logits=np.log(np.maximum(prior,1e-300))+loglike
        logits-=logits.max(1,keepdims=True); mu=np.exp(logits); mu/=mu.sum(1,keepdims=True)
    curves=[]
    for _ in range(count):
        for m in range(3): x[:,m]=transition(x[:,m],step,m)
        curves.append(np.einsum('bm,bmd->bd',mu,x[...,:3]))
    return np.stack(curves,1)


class VelocityGRU(nn.Module):
    """Causal quadratic velocity estimates -> GRU -> future velocity -> integral.

    Method adaptation, not the author's VECTOR architecture or checkpoint.
    Every historical derivative uses only samples up to that historical instant.
    """
    def __init__(self, config):
        super().__init__(); self.config=config
        self.encoder=nn.GRU(3,config.hidden,batch_first=True)
        self.head=nn.Linear(config.hidden,3*config.horizon)
        nn.init.zeros_(self.head.weight); nn.init.zeros_(self.head.bias)
        n=config.fit_points
        t=torch.arange(1-n,1,dtype=torch.float32)*config.dt
        self.register_buffer('derivative',torch.linalg.pinv(torch.stack((t*0+1,t,.5*t*t),-1))[1])
    def forward(self,history):
        c=self.config
        _,p,v,_,_,_=prepare(history,c)
        windows=history[...,:3].unfold(1,c.fit_points,1)
        velocity=torch.einsum('btcn,n->btc',windows-windows[...,-1:],self.derivative)
        _,h=self.encoder(velocity/5)
        future=v[:,None]+self.head(h[-1]).reshape(-1,c.horizon,3)
        return {'position':p[:,None]+c.dt*future.cumsum(1),'velocity':future}

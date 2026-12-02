"""Reload formal benchmark checkpoints; input [batch,31,7] observed xyz,wxyz."""
import torch
from torch import nn
from uav_hybrid.model import Config, Forecaster
from uav_limm.config import ModelConfig
from uav_limm.limm import LIMM
from .methods import VelocityGRU


class Predictor(nn.Module):
    def __init__(self,model,name):
        super().__init__(); self.model=model; self.name=name
    def forward(self,history):
        if history.ndim!=3 or history.shape[1:]!=(31,7):
            raise ValueError('Expected [batch,31,7] finite pose history spanning 3 seconds')
        if not torch.isfinite(history).all(): raise ValueError('Nonfinite history')
        if self.name=='LIMM-Adapted':
            origin=history[:,:1,:3]
            return self.model(history[...,:3]-origin)['positions']+origin
        return self.model(history)['position']


def load(path):
    payload=torch.load(path,map_location='cpu',weights_only=True)
    name=payload['name']
    if name=='LIMM-Adapted': model=LIMM(ModelConfig(**payload['config']))
    elif name=='Velocity-GRU': model=VelocityGRU(Config(**payload['config']))
    else:
        kinds={'GRU-P':'gru_position','GRU-Pose':'gru','Hybrid-Reference':'hybrid'}
        if name not in kinds: raise ValueError('Unknown benchmark checkpoint kind')
        model=Forecaster(Config(**payload['config']),kinds[name])
    model.load_state_dict(payload['state_dict'])
    return Predictor(model,name).eval()

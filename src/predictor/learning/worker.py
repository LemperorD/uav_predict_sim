"""Private synchronous predictor transport. stdout is reserved for the protocol."""
import argparse
import math
import sys

import numpy as np
import torch


class Backend:
    def __init__(self, algorithm, checkpoint, step, count):
        if algorithm == 'limm':
            from uav_limm.runtime import StreamingPredictor
        elif algorithm in ('hybrid', 'gru', 'gru_position'):
            from uav_hybrid.runtime import StreamingPredictor
        elif algorithm == 'learned_ca':
            from uav_differentiation.runtime import StreamingDifferentiator as StreamingPredictor
        else:
            raise ValueError(f'Unknown learning algorithm: {algorithm}')
        self.stream = StreamingPredictor.from_checkpoint(checkpoint)
        self.algorithm, self.step, self.count = algorithm, step, count
        cfg = self.stream.model.config
        if algorithm != 'learned_ca':
            if not math.isclose(step, cfg.dt, rel_tol=1e-6) or not 1 <= count <= cfg.horizon:
                raise ValueError('prediction_step must equal checkpoint dt; prediction_steps must not exceed its horizon')
        if algorithm in ('hybrid', 'gru', 'gru_position') and self.stream.model.kind != algorithm:
            raise ValueError(f'{algorithm} requires a {algorithm} checkpoint, got {self.stream.model.kind}')
        self.reset()

    def reset(self):
        self.stream.reset()
        self.next_sample = None

    def update(self, timestamp, position, quaternion):
        s = self.stream
        if self.algorithm == 'limm':
            dt = s.model.config.dt
            if self.next_sample is None:
                self.next_sample = timestamp
            if timestamp < self.next_sample - 1e-7:
                return []
            if timestamp - self.next_sample > dt * s.tolerance:
                self.reset()
                self.next_sample = timestamp
            s.update(timestamp, position)
            self.next_sample += dt
        elif not s.update(timestamp, position, quaternion):
            return []
        if not s.ready:
            return []
        if self.algorithm == 'learned_ca':
            state = s.estimate()
            t = np.arange(1, self.count + 1)[:, None] * self.step
            result = state['position'] + t * state['velocity'] + .5*t*t*state['acceleration']
        else:
            result = s.predict()[:self.count]
        if np.shape(result) != (self.count, 3) or not np.isfinite(result).all():
            raise ValueError('Invalid learned trajectory')
        return result


def main():
    p = argparse.ArgumentParser()
    p.add_argument('algorithm'); p.add_argument('checkpoint')
    p.add_argument('step', type=float); p.add_argument('count', type=int)
    args = p.parse_args()
    torch.set_num_threads(1)
    backend = Backend(args.algorithm, args.checkpoint, args.step, args.count)
    print('READY', flush=True)
    for line in sys.stdin:
        if line.strip() == 'RESET':
            backend.reset(); print('OK', flush=True); continue
        values = list(map(float, line.split()))
        if len(values) != 8:
            raise ValueError('Expected timestamp, XYZ, WXYZ')
        result = backend.update(values[0], values[1:4], values[4:])
        print(len(result), *np.asarray(result).reshape(-1), flush=True)


if __name__ == '__main__':
    main()

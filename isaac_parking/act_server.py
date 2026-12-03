"""Run in the existing patched Conda lerobot environment. Localhost only.
No ROS and no physical robot commands. Only one sequential simulator client.
"""
import argparse
import json
import time
from http.server import BaseHTTPRequestHandler,HTTPServer
from pathlib import Path
import numpy as np
import torch
from lerobot.policies.act.modeling_act import ACTPolicy
from lerobot.policies.factory import make_pre_post_processors


def main():
    parser=argparse.ArgumentParser()
    parser.add_argument('--checkpoint',default='outputs/act_slow_001/checkpoints/004000/pretrained_model')
    parser.add_argument('--device',choices=['cpu','cuda'],default='cuda')
    parser.add_argument('--port',type=int,default=8765)
    args=parser.parse_args()
    checkpoint=Path(args.checkpoint).resolve()
    if not (checkpoint/'model.safetensors').is_file():
        raise SystemExit(f'Checkpoint not found: {checkpoint}')
    policy=ACTPolicy.from_pretrained(str(checkpoint))
    policy.to(args.device).eval()
    policy.config.device=args.device
    policy.config.n_action_steps=1
    features=policy.config.input_features
    if set(features)!={'observation.environment_state'} or tuple(features['observation.environment_state'].shape)!=(200,):
        raise SystemExit('Expected the 200-D LiDAR-only checkpoint')
    pre,post=make_pre_post_processors(
        policy.config,pretrained_path=str(checkpoint),
        preprocessor_overrides={
            'device_processor':{'device':args.device},
            'normalizer_processor':{'device':args.device},
        },
        postprocessor_overrides={
            'unnormalizer_processor':{'device':args.device},
        },
    )

    def predict(observation):
        obs=np.asarray(observation,dtype=np.float32)
        if obs.shape!=(200,) or not np.isfinite(obs).all():
            raise ValueError('Expected 200 finite floats')
        with torch.inference_mode():
            batch=pre({'observation.environment_state':torch.from_numpy(obs)})
            result=post(policy.select_action(batch)).detach().cpu().numpy().reshape(-1)
        if result.shape!=(3,) or not np.isfinite(result).all():
            raise ValueError('Policy returned invalid action')
        return result.tolist()

    # Exercise inference before opening the port: detects missing earlier ACT fix.
    predict(np.r_[np.ones(100),np.ones(100)])
    policy.reset()

    class Handler(BaseHTTPRequestHandler):
        def reply(self,status,value):
            data=json.dumps(value,allow_nan=False).encode()
            self.send_response(status)
            self.send_header('Content-Type','application/json')
            self.send_header('Content-Length',str(len(data)))
            self.end_headers()
            self.wfile.write(data)
        def do_GET(self):
            if self.path!='/health':
                self.reply(404,{'error':'Unknown endpoint'});return
            self.reply(200,{'ready':True,'checkpoint':str(checkpoint),'device':args.device,
                            'observation_dim':200,'action_fields':['vx','vy','wz'],
                            'n_action_steps':1})
        def do_POST(self):
            try:
                size=int(self.headers.get('Content-Length','0'))
                if not 0<size<20000:raise ValueError('Invalid request size')
                body=json.loads(self.rfile.read(size))
                if self.path=='/reset':
                    policy.reset();self.reply(200,{'reset':True});return
                if self.path!='/predict':
                    self.reply(404,{'error':'Unknown endpoint'});return
                start=time.perf_counter();action=predict(body['observation'])
                self.reply(200,{'action':action,'inference_ms':1000*(time.perf_counter()-start),
                                'sequence':body.get('sequence')})
            except Exception as exc:
                self.reply(400,{'error':str(exc)})
        def log_message(self,*args):
            pass

    server=HTTPServer(('127.0.0.1',args.port),Handler)
    print(f'ACT READY http://127.0.0.1:{args.port} | {args.device}',flush=True)
    print(f'Checkpoint: {checkpoint}',flush=True)
    print('Keep this terminal open. Ctrl+C stops server.',flush=True)
    try:server.serve_forever()
    except KeyboardInterrupt:pass
    finally:server.server_close()

if __name__=='__main__':main()

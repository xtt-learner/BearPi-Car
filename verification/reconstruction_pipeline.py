"""Repeat real dashboard uploads; verify navigation without activating or moving.

Requires the local backend, COLMAP and locally cached recognition models.
Example: python verification/reconstruction_pipeline.py F:/photos --repeat 2 --gs-final
"""
import argparse
import json
from pathlib import Path
import time
from urllib.request import Request, ProxyHandler, build_opener


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('images', type=Path)
    parser.add_argument('--url', default='http://127.0.0.1:8876')
    parser.add_argument('--repeat', type=int, choices=range(1, 6), default=2)
    parser.add_argument('--gs-final', action='store_true')
    parser.add_argument('--target', default='cup')
    parser.add_argument('--marker-cm', type=float, default=5.)
    parser.add_argument('--width-cm', type=float, default=17.)
    parser.add_argument('--length-cm', type=float, default=17.)
    parser.add_argument('--report', type=Path, default=Path('local_runtime/pipeline_verification.json'))
    args = parser.parse_args()
    photos = sorted(p for p in args.images.iterdir() if p.suffix.lower() in ('.jpg', '.jpeg', '.png'))
    if not 2 <= len(photos) <= 40:
        parser.error('Select a folder with 2–40 photos')
    opener = build_opener(ProxyHandler({}))

    def request(path, data=None, headers=None):
        with opener.open(Request(args.url.rstrip('/') + path, data=data, headers=headers or {}),
                         timeout=120) as response:
            return json.load(response)

    report = []
    for index in range(args.repeat):
        if request('/reconstruction')['state'] in ('running', 'uploading'):
            raise RuntimeError('Another reconstruction is running; leave it untouched')
        manifest = dict(name=args.images.name, train_gs=args.gs_final and index == args.repeat - 1,
                        auto_targets=True, marker_size_cm=args.marker_cm, car_shape='rectangle',
                        car_width_cm=args.width_cm, car_length_cm=args.length_cm,
                        table_support_mode='flat_tabletop', cup_action='contact',
                        photos=[dict(name=p.name, size=p.stat().st_size) for p in photos])
        encoded = json.dumps(manifest).encode('utf-8')
        job = request('/reconstruction', encoded + b''.join(p.read_bytes() for p in photos),
                      {'Content-Type': 'application/octet-stream', 'X-Photo-Manifest-Bytes': str(len(encoded))})
        job_id = job['id']
        print(json.dumps(dict(uploaded=job_id, round=index + 1)), flush=True)
        deadline = time.monotonic() + 1200
        last_stage = None
        while job['state'] in ('running', 'uploading'):
            if time.monotonic() > deadline:
                raise TimeoutError(job_id)
            stage = (job['state'], job.get('stage'))
            if stage != last_stage:
                print(json.dumps(dict(job=job_id, stage=stage)), flush=True)
                last_stage = stage
            time.sleep(2)
            job = request('/reconstruction')
            if job['id'] != job_id:
                raise RuntimeError('Job replaced during verification')
        scene = job.get('semantic_scene', {})
        record = dict(job=job_id, state=job['state'], points=job.get('points'),
                      gs_ready=bool(job.get('gs_url')), calibration=scene.get('calibration'),
                      targets=[{k: t.get(k) for k in ('id', 'reachability', 'turn_deg', 'distance_cm')}
                               for t in scene.get('targets', [])])
        report.append(record)
        args.report.parent.mkdir(parents=True, exist_ok=True)
        args.report.write_text(json.dumps(report, indent=2), encoding='utf-8')
        if job['state'] != 'completed' or scene.get('calibration', {}).get('state') != 'ready':
            raise AssertionError(record)
        if not any(t['id'] == args.target and t['reachability'] == 'reachable' for t in record['targets']):
            raise AssertionError(record)
        if manifest['train_gs'] and not record['gs_ready']:
            raise AssertionError('GS export failed: ' + job_id)
        print(json.dumps(dict(passed=job_id, targets=record['targets'])), flush=True)
    print('All uploads passed. No activation, navigation or pulse requests were made.', flush=True)


if __name__ == '__main__':
    main()

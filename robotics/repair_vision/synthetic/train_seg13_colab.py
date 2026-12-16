"""Colab(GPU)에서 YOLO26-seg 13종 학습 · 비교 · 제한 랜덤서치 · 최종 학습 · 평가 (노트북에서 %run 으로 실행).

  %run /content/drive/MyDrive/cobot3_seg13/train_seg13_colab.py --stage compare --data-zip <zip> --tag main
  stage: smoke | compare | search | final | report

- 데이터: Drive 의 zip 을 /content 로 복사 · 압축 해제 (원본 PNG/마스크는 로컬 PC 에만 있음).
- 저장: 학습은 /content/runs 에서 하고 epoch 마다 results.csv · last.pt · best.pt 를 Drive(<root>/runs/<tag>/<name>)로 복사.
  같은 명령을 다시 실행하면 끝난 run 은 건너뛰고, 중단된 run 은 Drive 의 last.pt 로 이어서 학습한다.
- W&B: Ultralytics 내장 W&B 연동은 끈다(best.pt 를 artifact 로 올리기 때문). 대신 설정 · epoch 지표만 직접 기록.
  이미지 · 데이터 · 가중치 · 자격증명은 올리지 않는다. 키는 노트북이 환경변수로 넣어 주며 이 스크립트는 읽거나 출력하지 않는다.
- 진행률: tqdm.auto 로 전체(모든 run 의 epoch 합) · 현재 run epoch · batch 진행률.
"""
import argparse
import csv
import glob
import json
import math
import os
import random
import shutil
import subprocess
import sys
import time
import zipfile

ap = argparse.ArgumentParser()
ap.add_argument('--stage', required=True, choices=['smoke', 'compare', 'search', 'final', 'report'])
ap.add_argument('--root', default='/content/drive/MyDrive/cobot3_seg13')
ap.add_argument('--data-zip', default='')
ap.add_argument('--data-dir', default='', help='이미 풀린 데이터셋 폴더(data.yaml 포함) — 로컬 실행용, 지정하면 zip 은 쓰지 않음')
ap.add_argument('--local-runs', default='/content/runs_seg13', help='학습 작업 폴더 (로컬 실행 시 변경)')
ap.add_argument('--tag', default='main')
ap.add_argument('--models', default='yolo26s-seg,yolo26m-seg,yolo26l-seg')
ap.add_argument('--epochs', type=int, default=12)
ap.add_argument('--imgsz', type=int, default=640)
ap.add_argument('--batch', type=int, default=16)
ap.add_argument('--trials', type=int, default=4)
ap.add_argument('--search-models', default='', help='비우면 compare 결과 상위 1개')
ap.add_argument('--search-imgsz', default='640,960')
ap.add_argument('--final-from', default='', help='비우면 search/compare 중 test 아닌 val mask mAP50-95 최고 설정')
ap.add_argument('--seed', type=int, default=0)
ap.add_argument('--wandb-project', default='cobot3-seg13')
ap.add_argument('--workers', type=int, default=4)
ap.add_argument('--fraction', type=float, default=1.0)
ap.add_argument('--final-hyp', default='', help='final 에 덮어쓸 하이퍼파라미터 (예: hsv_h=0.5)')
ap.add_argument('--final-model', default='', help='지정하면 compare/search 결과 없이 이 모델을 BASE_HYP 로 final 학습 (로컬 실행용)')
ap.add_argument('--final-suffix', default='', help='final run 이름 접미사')
args = ap.parse_args(globals().get('_ARGV')) if globals().get('_ARGV') else ap.parse_args()

from tqdm.auto import tqdm  # noqa: E402

ROOT = args.root
RUNS_DRIVE = os.path.join(ROOT, 'runs', args.tag)
os.makedirs(RUNS_DRIVE, exist_ok=True)
LOCAL = '/content/seg13_data'
LOCAL_RUNS = args.local_runs


def sh(cmd):
    return subprocess.run(cmd, shell=True, check=True, capture_output=True, text=True).stdout


def ensure_data():
    if args.data_dir:
        d = os.path.abspath(args.data_dir)
        fixed = os.path.join(d, 'data_abs.yaml')
        open(fixed, 'w').write(open(os.path.join(d, 'data.yaml')).read().replace('path: .', f'path: {d}'))
        return fixed, d
    marker = os.path.join(LOCAL, os.path.basename(args.data_zip) + '.ok')
    if not os.path.exists(marker):
        shutil.rmtree(LOCAL, ignore_errors=True)
        os.makedirs(LOCAL)
        local_zip = '/content/' + os.path.basename(args.data_zip)
        shutil.copy(args.data_zip, local_zip)
        with zipfile.ZipFile(local_zip) as z:
            z.extractall(LOCAL)
        open(marker, 'w').write('ok')
    yamls = glob.glob(os.path.join(LOCAL, '**', 'data.yaml'), recursive=True)
    y = yamls[0]
    d = os.path.dirname(y)
    txt = open(y).read().replace('path: .', f'path: {d}')
    fixed = os.path.join(d, 'data_abs.yaml')
    open(fixed, 'w').write(txt)
    return fixed, d


DATA, DATA_DIR = ensure_data()
from ultralytics import YOLO, settings  # noqa: E402

# 설치된 버전에 있는 연동 키만 끈다 (8.4.x 에는 neptune 키가 없어 KeyError 났던 것 · 2026-12-12 smoke 1차)
_off = {k: False for k in ('wandb', 'tensorboard', 'mlflow', 'comet', 'clearml', 'neptune', 'dvc', 'raytune') if k in settings}
settings.update(_off)
print('[settings] 끈 연동:', sorted(_off), '| wandb 내장 연동:', settings.get('wandb'))
try:
    import wandb
except ImportError:
    wandb = None
USE_WANDB = wandb is not None and bool(os.environ.get('WANDB_API_KEY'))
WANDB_ENTITY = None
WANDB_NOTE = None
if USE_WANDB:
    # 이 계정은 기본 entity 가 없어 resume 조회가 400 (2026-12-12 smoke 2차) → 본인 entity 를 API 로 찾아 명시
    try:
        _api = wandb.Api()
        WANDB_ENTITY = os.environ.get('WANDB_ENTITY') or _api.default_entity or getattr(_api.viewer, 'entity', None) or _api.viewer.username
        os.environ['WANDB_ENTITY'] = WANDB_ENTITY
    except Exception as e:  # noqa: BLE001
        USE_WANDB, WANDB_NOTE = False, f'wandb entity 조회 실패: {type(e).__name__}: {e}'


def wandb_project_access():
    """프로젝트 공개 범위 조회 (GraphQL · 실패하면 None) — 값만 기록, 바꾸지 않음."""
    try:
        from wandb_gql import gql
        q = gql('query P($e: String!, $p: String!) { project(name: $p, entityName: $e) { access } }')
        r = wandb.Api().client.execute(q, {'e': WANDB_ENTITY, 'p': args.wandb_project})
        return (r.get('project') or {}).get('access')
    except Exception as e:  # noqa: BLE001
        return f'unknown ({type(e).__name__})'

ENV = {'gpu': sh('nvidia-smi --query-gpu=name,memory.total --format=csv,noheader').strip(),
       'ultralytics': __import__('ultralytics').__version__, 'torch': __import__('torch').__version__,
       'python': sh(f'{sys.executable} --version').strip()}
json.dump(ENV, open(os.path.join(RUNS_DRIVE, 'env.json'), 'w'), indent=1)
print('[env]', ENV, 'wandb:', USE_WANDB)


def done_flag(name):
    return os.path.join(RUNS_DRIVE, name, 'DONE.json')


def sync(src_dir, name):
    dst = os.path.join(RUNS_DRIVE, name)
    os.makedirs(os.path.join(dst, 'weights'), exist_ok=True)
    for f in ('results.csv', 'args.yaml'):
        if os.path.exists(os.path.join(src_dir, f)):
            shutil.copy(os.path.join(src_dir, f), os.path.join(dst, f))
    for w in ('last.pt', 'best.pt'):
        p = os.path.join(src_dir, 'weights', w)
        if os.path.exists(p):
            shutil.copy(p, os.path.join(dst, 'weights', w + '.tmp'))
            os.replace(os.path.join(dst, 'weights', w + '.tmp'), os.path.join(dst, 'weights', w))


class Bars:
    def __init__(self, total_epochs, title):
        self.all = tqdm(total=total_epochs, desc=f'{title} 전체 epoch', position=0)
        self.ep = None
        self.bt = None

    def start_run(self, name, epochs, start_epoch=0):
        if self.ep:
            self.ep.close()
        self.ep = tqdm(total=epochs, initial=start_epoch, desc=f'{name} epoch', position=1, leave=True)


def train_one(name, model_name, bars, epochs, imgsz, batch, hyp, stage):
    if os.path.exists(done_flag(name)):
        info = json.load(open(done_flag(name)))
        bars.all.update(epochs)
        print(f'[skip] {name} 완료됨 · val mask mAP50-95 {info.get("val_mask_map50_95")}')
        return info
    local_dir = os.path.join(LOCAL_RUNS, args.tag, name)
    drive_last = os.path.join(RUNS_DRIVE, name, 'weights', 'last.pt')
    resume = os.path.exists(drive_last)
    if resume:
        os.makedirs(os.path.join(local_dir, 'weights'), exist_ok=True)
        shutil.copy(drive_last, os.path.join(local_dir, 'weights', 'last.pt'))
        for f in ('results.csv', 'args.yaml'):
            if os.path.exists(os.path.join(RUNS_DRIVE, name, f)):
                shutil.copy(os.path.join(RUNS_DRIVE, name, f), os.path.join(local_dir, f))
        model = YOLO(os.path.join(local_dir, 'weights', 'last.pt'))
    else:
        model = YOLO(model_name + '.pt')
    run = None
    cfg = dict(model=model_name, epochs=epochs, imgsz=imgsz, batch=batch, seed=args.seed, stage=stage, **hyp)
    wandb_note = WANDB_NOTE
    if USE_WANDB:
        try:
            # run id 는 시도마다 새로 만들고 Drive 에 저장 (실패한 시도가 같은 id 를 점유해 'run ID in use' 났던 것 · 2026-12-12)
            idf = os.path.join(RUNS_DRIVE, name, 'wandb_id.txt')
            os.makedirs(os.path.dirname(idf), exist_ok=True)
            if resume and os.path.exists(idf):
                wid = open(idf).read().strip()
            else:
                wid = f'{args.tag}-{name}-{int(time.time()):x}'.replace('.', '_')
                open(idf, 'w').write(wid)
            run = wandb.init(entity=WANDB_ENTITY, project=args.wandb_project, name=f'{args.tag}-{name}',
                             id=wid, resume='allow',
                             config={**cfg, 'env': ENV, 'data': os.path.basename(args.data_zip)}, reinit=True)
            acc = wandb_project_access()
            print(f'[wandb] project {args.wandb_project} access={acc}')
            wandb_note = f'access={acc}'
        except Exception as e:  # noqa: BLE001
            run = None
            wandb_note = f'wandb.init 실패 → 지표는 Drive CSV 에만: {type(e).__name__}: {str(e)[:200]}'
            print('[wandb]', wandb_note)
    start_epoch = 0
    if resume and os.path.exists(os.path.join(local_dir, 'results.csv')):
        start_epoch = max(0, len(open(os.path.join(local_dir, 'results.csv')).read().strip().splitlines()) - 1)
    bars.start_run(name, epochs, start_epoch)
    bars.all.update(start_epoch)
    state = {'t0': time.time()}

    def on_train_epoch_start(tr):
        if bars.bt:
            bars.bt.close()
        bars.bt = tqdm(total=len(tr.train_loader), desc=f'{name} e{tr.epoch + 1} batch', position=2, leave=False)

    def on_train_batch_end(tr):
        bars.bt.update(1)

    def on_fit_epoch_end(tr):
        bars.ep.update(1)
        bars.all.update(1)
        m = {k.replace('(', '_').replace(')', ''): float(v) for k, v in tr.metrics.items()}
        m.update({'epoch': tr.epoch + 1, 'lr': float(tr.optimizer.param_groups[0]['lr']), 'epoch_time_s': time.time() - state['t0']})
        state['t0'] = time.time()
        if run:
            run.log(m, step=tr.epoch + 1)

    def on_model_save(tr):
        sync(str(tr.save_dir), name)

    for k, f in (('on_train_epoch_start', on_train_epoch_start), ('on_train_batch_end', on_train_batch_end),
                 ('on_fit_epoch_end', on_fit_epoch_end), ('on_model_save', on_model_save)):
        model.add_callback(k, f)
    t0 = time.time()
    try:
        if resume:
            model.train(resume=True, workers=args.workers)
        else:
            kw = {k: v for k, v in hyp.items() if k != 'gray_p'}
            if hyp.get('gray_p', 0) > 0:   # 회색조 변환 (색 의존 감소) · augmentations 인자 지원 여부는 설치본에서 확인 (2026-12-13)
                import albumentations as A
                kw['augmentations'] = [A.ToGray(p=float(hyp['gray_p']))]
            model.train(data=DATA, epochs=epochs, imgsz=imgsz, batch=batch, seed=args.seed, deterministic=False,
                        project=os.path.join(LOCAL_RUNS, args.tag), name=name, exist_ok=True, workers=args.workers,
                        save_period=-1, plots=True, verbose=False, fraction=args.fraction, patience=100, **kw)
    finally:
        if bars.bt:
            bars.bt.close()
    sync(local_dir, name)
    best = os.path.join(local_dir, 'weights', 'best.pt')
    val = YOLO(best).val(data=DATA, split='val', imgsz=imgsz, batch=batch, plots=False, verbose=False)
    info = {'name': name, 'model': model_name, 'stage': stage, 'epochs': epochs, 'imgsz': imgsz, 'batch': batch, 'hyp': hyp,
            'val_mask_map50_95': float(val.seg.map), 'val_mask_map50': float(val.seg.map50),
            'val_box_map50_95': float(val.box.map), 'train_wall_s': time.time() - t0, 'resumed': resume, 'env': ENV, 'wandb': wandb_note}
    for p in glob.glob(os.path.join(local_dir, '*.png')) + glob.glob(os.path.join(local_dir, '*.jpg')):
        os.makedirs(os.path.join(RUNS_DRIVE, name, 'plots'), exist_ok=True)
        shutil.copy(p, os.path.join(RUNS_DRIVE, name, 'plots'))
    json.dump(info, open(done_flag(name), 'w'), indent=1)
    if run:
        run.summary.update({k: v for k, v in info.items() if isinstance(v, (int, float))})
        run.finish()
    print(f'[done] {name}: val mask mAP50-95 {info["val_mask_map50_95"]:.4f} ({info["train_wall_s"] / 60:.1f} min)')
    return info


def results_rows():
    rows = []
    for f in sorted(glob.glob(os.path.join(RUNS_DRIVE, '*', 'DONE.json'))):
        rows.append(json.load(open(f)))
    return rows


# optimizer=auto 는 lr0 를 무시하므로 SGD 명시 · mosaic 기본 끔(얇은 공구 보호 · 사용자 지시) — 약한 mosaic 은 search 후보로만
BASE_HYP = {'optimizer': 'SGD', 'lr0': 0.01, 'mosaic': 0.0, 'close_mosaic': 0}
if args.stage in ('smoke', 'compare'):
    models = args.models.split(',')
    bars = Bars(len(models) * args.epochs, args.stage)
    for mname in models:
        name = f'{args.stage}_{mname}_{args.imgsz}_e{args.epochs}'
        train_one(name, mname, bars, args.epochs, args.imgsz, args.batch, dict(BASE_HYP), args.stage)
elif args.stage == 'search':
    rows = [r for r in results_rows() if r['stage'] == 'compare']
    cands = args.search_models.split(',') if args.search_models else [max(rows, key=lambda r: r['val_mask_map50_95'])['model']]
    rng = random.Random(args.seed + 7)
    sizes = [int(s) for s in args.search_imgsz.split(',')]
    trials = []
    # 짝(t//2) 마다 무작위 하이퍼파라미터를 한 번만 뽑아 짝 안에서는 mosaic 만 다르게 → mosaic OFF/ON 을 같은 split·예산에서 비교 (2026-12-13)
    pair_hyp = {}
    for t in range(args.trials):
        p = t // 2
        if p not in pair_hyp:
            pair_hyp[p] = {'optimizer': 'SGD', 'lr0': round(10 ** rng.uniform(math.log10(0.003), math.log10(0.02)), 5),
                           'scale': rng.choice([0.3, 0.5]), 'degrees': rng.choice([0.0, 10.0]), 'hsv_v': rng.choice([0.3, 0.5])}
        trials.append({'model': cands[t % len(cands)], 'imgsz': sizes[p % len(sizes)],   # 짝 단위 imgsz x (mosaic 0, 0.3)
                       'hyp': {**pair_hyp[p], 'mosaic': [0.0, 0.3][t % 2]}})
        trials[-1]['hyp']['close_mosaic'] = max(1, args.epochs // 3) if trials[-1]['hyp']['mosaic'] > 0 else 0
    json.dump(trials, open(os.path.join(RUNS_DRIVE, 'search_plan.json'), 'w'), indent=1)
    bars = Bars(len(trials) * args.epochs, 'search')
    for i, tr in enumerate(trials):
        b = args.batch if tr['imgsz'] <= 640 else max(2, args.batch // 2)
        name = f'search{i}_{tr["model"]}_{tr["imgsz"]}_e{args.epochs}'
        train_one(name, tr['model'], bars, args.epochs, tr['imgsz'], b, tr['hyp'], 'search')
elif args.stage == 'final':
    rows = [r for r in results_rows() if r['stage'] in ('compare', 'search')]
    if args.final_model:
        src = {'name': 'manual_' + args.final_model, 'model': args.final_model, 'imgsz': args.imgsz, 'batch': args.batch,
               'hyp': dict(BASE_HYP), 'val_mask_map50_95': None}
    else:
      src = next((r for r in rows if r['name'] == args.final_from), None) if args.final_from else max(rows, key=lambda r: r['val_mask_map50_95'])
    # 'hsv_h=0.5,bgr=0.1' 형식 (노트북 %run 이 { } 를 변수 확장으로 해석해 JSON 을 못 넘김 · 2026-12-13)
    over = {kv.split('=')[0].strip(): float(kv.split('=')[1]) for kv in args.final_hyp.split(',') if '=' in kv}
    hyp = {**src['hyp'], **over}
    json.dump({'selected_from': src['name'], 'reason': 'compare/search 중 val mask mAP50-95 최고 (test 는 선정에 쓰지 않음)',
               'val_mask_map50_95': src['val_mask_map50_95'], 'override': over,
               'override_reason': '에셋 색이 고정(예: 드릴=빨강)이라 색만으로 분류할 위험 → hue 증강을 선정과 무관하게 추가. 같은 색 val 로는 효과를 잴 수 없어 색 견고성 평가(color_robustness.csv)로 확인'},
              open(os.path.join(RUNS_DRIVE, 'final_selection.json'), 'w'), indent=1)
    bars = Bars(args.epochs, 'final')
    name = f'final_{src["model"]}_{src["imgsz"]}_e{args.epochs}{args.final_suffix}'
    train_one(name, src['model'], bars, args.epochs, src['imgsz'], src['batch'], hyp, 'final')

if args.stage in ('report', 'smoke', 'final'):
    import matplotlib
    matplotlib.use('Agg')
    import matplotlib.pyplot as plt
    import numpy as np
    from PIL import Image
    rows = results_rows()
    names = [n for n in open(os.path.join(DATA_DIR, 'data.yaml')).read().split('names:')[1].strip().splitlines()]
    cls_names = [n.split(':', 1)[1].strip() for n in names]
    rep_dir = os.path.join(RUNS_DRIVE, 'report')
    os.makedirs(rep_dir, exist_ok=True)
    summ, per_cls = [], []
    for r in tqdm(rows, desc='test 평가'):
        best = os.path.join(RUNS_DRIVE, r['name'], 'weights', 'best.pt')
        t = YOLO(best).val(data=DATA, split='test', imgsz=r['imgsz'], batch=r['batch'], plots=False, verbose=False)
        rec = {int(c): float(t.seg.r[i]) for i, c in enumerate(t.seg.ap_class_index)}
        mp = {int(c): float(t.seg.maps[c]) for c in t.seg.ap_class_index}
        summ.append({'name': r['name'], 'model': r['model'], 'stage': r['stage'], 'imgsz': r['imgsz'], 'epochs': r['epochs'],
                     'batch': r['batch'], 'hyp': json.dumps(r['hyp']), 'val_mask_map50_95': round(r['val_mask_map50_95'], 4),
                     'test_mask_map50_95': round(float(t.seg.map), 4), 'test_mask_map50': round(float(t.seg.map50), 4),
                     'test_box_map50_95': round(float(t.box.map), 4), 'test_mask_mean_recall': round(float(t.seg.mr), 4),
                     'train_wall_min': round(r['train_wall_s'] / 60, 1),
                     'speed_inference_ms': round(float(t.speed.get('inference', float('nan'))), 2)})
        for c in range(len(cls_names)):
            per_cls.append({'name': r['name'], 'class': cls_names[c], 'test_mask_recall': round(rec.get(c, float('nan')), 4),
                            'test_mask_map50_95': round(mp.get(c, float('nan')), 4)})
    with open(os.path.join(rep_dir, 'summary.csv'), 'w', newline='') as f:
        w = csv.DictWriter(f, fieldnames=list(summ[0].keys()))
        w.writeheader()
        w.writerows(summ)
    with open(os.path.join(rep_dir, 'per_class.csv'), 'w', newline='') as f:
        w = csv.DictWriter(f, fieldnames=list(per_cls[0].keys()))
        w.writeheader()
        w.writerows(per_cls)
    # 색 견고성: test 이미지를 흑백 · 색상(hue) 회전으로 바꿔 같은 라벨로 평가 → 색에 기대는 정도 (2026-12-13 사용자 우려)
    import cv2
    variants = {'gray': None, 'hue+60': 30, 'hue+120': 60}   # OpenCV hue 0-180 단위
    test_imgs = sorted(glob.glob(os.path.join(DATA_DIR, 'images', 'test', '*')))
    vyaml = {}
    for v, dh in variants.items():
        vd = os.path.join(os.path.dirname(LOCAL_RUNS.rstrip('/')), 'seg13_color', v)
        if not os.path.exists(os.path.join(vd, '.ok')):
            os.makedirs(os.path.join(vd, 'images', 'test'), exist_ok=True)
            if not os.path.exists(os.path.join(vd, 'labels')):
                os.symlink(os.path.join(DATA_DIR, 'labels'), os.path.join(vd, 'labels'))
            for ip in tqdm(test_imgs, desc=f'색 변형 {v}', leave=False):
                im = cv2.imread(ip)
                if dh is None:
                    im = cv2.cvtColor(cv2.cvtColor(im, cv2.COLOR_BGR2GRAY), cv2.COLOR_GRAY2BGR)
                else:
                    hsv = cv2.cvtColor(im, cv2.COLOR_BGR2HSV)
                    hsv[..., 0] = ((hsv[..., 0].astype(int) + dh) % 180).astype(np.uint8)
                    im = cv2.cvtColor(hsv, cv2.COLOR_HSV2BGR)
                cv2.imwrite(os.path.join(vd, 'images', 'test', os.path.basename(ip)), im, [cv2.IMWRITE_JPEG_QUALITY, 95])
            open(os.path.join(vd, '.ok'), 'w').write('ok')
        y = os.path.join(vd, 'data.yaml')
        open(y, 'w').write(f'path: {vd}\ntrain: images/test\nval: images/test\ntest: images/test\nnames:\n' + '\n'.join('  ' + n.strip() for n in names) + '\n')
        vyaml[v] = y
    color_rows, color_cls = [], []
    base = {s_['name']: s_['test_mask_map50_95'] for s_ in summ}
    for r in tqdm(rows, desc='색 견고성 평가'):
        best = os.path.join(RUNS_DRIVE, r['name'], 'weights', 'best.pt')
        row = {'name': r['name'], 'hsv_h': r['hyp'].get('hsv_h', 0.015), 'test_original': base[r['name']]}
        for v, y in vyaml.items():
            t = YOLO(best).val(data=y, split='test', imgsz=r['imgsz'], batch=r['batch'], plots=False, verbose=False)
            row[f'test_{v}'] = round(float(t.seg.map), 4)
            rec = {int(c): float(t.seg.r[i]) for i, c in enumerate(t.seg.ap_class_index)}
            for c in range(len(cls_names)):
                color_cls.append({'name': r['name'], 'variant': v, 'class': cls_names[c], 'test_mask_recall': round(rec.get(c, float('nan')), 4)})
        color_rows.append(row)
    with open(os.path.join(rep_dir, 'color_robustness.csv'), 'w', newline='') as f:
        w = csv.DictWriter(f, fieldnames=list(color_rows[0].keys()))
        w.writeheader()
        w.writerows(color_rows)
    with open(os.path.join(rep_dir, 'color_robustness_per_class.csv'), 'w', newline='') as f:
        w = csv.DictWriter(f, fieldnames=list(color_cls[0].keys()))
        w.writeheader()
        w.writerows(color_cls)
    print(open(os.path.join(rep_dir, 'color_robustness.csv')).read())
    # 학습 곡선 (같은 축)
    fig, axs = plt.subplots(1, 3, figsize=(18, 5))
    for r in rows:
        p = os.path.join(RUNS_DRIVE, r['name'], 'results.csv')
        if not os.path.exists(p):
            continue
        rr = list(csv.DictReader(open(p)))
        k = {kk.strip(): kk for kk in rr[0].keys()}
        ep = [float(x[k['epoch']]) for x in rr]
        axs[0].plot(ep, [float(x[k['metrics/mAP50-95(M)']]) for x in rr], label=r['name'])
        axs[1].plot(ep, [float(x[k['val/seg_loss']]) for x in rr], label=r['name'])
        axs[2].plot(ep, [float(x[k['train/seg_loss']]) for x in rr], label=r['name'])
    for a, t in zip(axs, ('val mask mAP50-95', 'val seg_loss', 'train seg_loss')):
        a.set_title(t)
        a.set_xlabel('epoch')
        a.grid(alpha=.3)
    axs[0].legend(fontsize=7)
    plt.tight_layout()
    plt.savefig(os.path.join(rep_dir, 'learning_curves.png'), dpi=110)
    plt.close()
    # 동일 test 이미지 오버레이 (그룹별로 고르게 6장)
    man = json.load(open(os.path.join(DATA_DIR, 'manifest.json')))
    rng = random.Random(3)
    picks = []
    for g in ('tool_wrist', 'part_large', 'mixed'):
        lst = [m for m in man if m['split'] == 'test' and m['group'] == g and m['n_labels'] > 0]
        rng.shuffle(lst)
        picks += lst[:2]
    cols = []
    for r in rows:
        mdl = YOLO(os.path.join(RUNS_DRIVE, r['name'], 'weights', 'best.pt'))
        col = []
        for m in picks:
            res = mdl.predict(os.path.join(DATA_DIR, m['image']), imgsz=r['imgsz'], conf=0.25, retina_masks=True, verbose=False)[0]
            im = Image.fromarray(res.plot()[:, :, ::-1]).resize((480, 270))
            col.append(np.asarray(im))
        cols.append(np.vstack(col))
    if cols:
        Image.fromarray(np.hstack(cols)).save(os.path.join(rep_dir, 'same_image_overlays.jpg'), quality=88)
        json.dump({'columns': [r['name'] for r in rows], 'rows': [m['image'] for m in picks]}, open(os.path.join(rep_dir, 'same_image_overlays.json'), 'w'), indent=1)
    print(open(os.path.join(rep_dir, 'summary.csv')).read())

#!/usr/bin/env python3
"""Run the complete two-model learned pipeline privately on fixed val images."""
import argparse
import collections
import fcntl
import gzip
import hashlib
import json
from pathlib import Path
import re
import shlex
import subprocess
import sys
import time

import cv2
import numpy as np

ROOT = Path(__file__).resolve().parents[2]
WORK = ROOT / 'runtime/fcos_goal_20261108'


def sha(path):
    return hashlib.sha256(Path(path).read_bytes()).hexdigest()


def distribution(values):
    return dict(median=float(np.median(values)), p95=float(np.percentile(values, 95)), maximum=float(max(values)))


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument('--main-profile', type=Path, required=True)
    parser.add_argument('--refiner-controller', type=Path, required=True)
    parser.add_argument('--data', type=Path)
    parser.add_argument('--four-view-inventory', type=Path, help='Use recorded outdoor four-view groups without ground-truth scoring')
    parser.add_argument('--main-only', action='store_true', help='Paired processing-speed control with the ROI stage disabled')
    parser.add_argument('--maximum-rois', type=int, choices=[0, 8, 16, 32], default=0)
    parser.add_argument('--original-gate', type=float, default=.05)
    parser.add_argument('--main-reference', type=Path)
    parser.add_argument('--output', type=Path, required=True)
    parser.add_argument('--refiner-classes', type=int, choices=[3, 6], default=3)
    parser.add_argument('--refiner-compile-job', type=Path)
    parser.add_argument('--board-root', choices=['/map/conbine_navigation', '/tmp'], default='/map/conbine_navigation')
    args = parser.parse_args()
    if bool(args.data)==bool(args.four_view_inventory):
        raise ValueError('Choose fixed-val data or saved four-view benchmark inputs')
    if args.four_view_inventory and args.main_reference:
        raise ValueError('Four-view camera inputs have no same-image public-val reference')
    if not .05 <= args.original_gate <= 1:
        raise ValueError('Expected an explicit existing proposal gate')
    profile = json.loads(args.main_profile.read_bytes())
    refiner_controller = json.loads(args.refiner_controller.read_bytes())
    expected_status = 'completed_classifier_only_validation' if args.refiner_classes == 6 else 'completed_conditional_classifier_validation'
    if profile['active_model'] != 'trained_selftest6' or refiner_controller['status'] != expected_status:
        raise ValueError('Expected learned six-class detector and completed matching private classifier deployment')
    main_deployment, roi_deployment = profile['deployment'], refiner_controller['deployment']
    for deployment in [main_deployment, roi_deployment]:
        if not re.fullmatch(r'(?:/map/conbine_navigation|/tmp)/fcos-(?:six|six-roi|refiner)-[A-Za-z0-9]+/model\.hbm', deployment['model']):
            raise ValueError('Only already staged private task models are used')
    proof_path = WORK / 'cascade_cpu_equivalence.json'
    proof = json.loads(proof_path.read_bytes())
    helper = Path(__file__).with_name('fcos_cascade_ops.py')
    if not proof['passed'] or proof['helper_sha256'] != sha(helper):
        raise ValueError('Need actual saved-stream pixel-equivalence verification')
    if main_deployment.get('input_size',896)!=896:
        higher=json.loads((WORK/'cascade_high_resolution_equivalence.json').read_bytes())
        if not higher['passed'] or higher['helper_sha256']!=sha(helper) or main_deployment['input_size'] not in higher['tested_sizes']:
            raise ValueError('Need verified higher-resolution actual input tensors')
    staging = json.loads((args.main_profile.parent / 'staging.json').read_bytes())
    main_info_path = Path(staging['source_compile_job']) / 'model_info.json'
    roi_compile_job = args.refiner_compile_job or refiner_controller.get('compile_job')
    if not roi_compile_job:
        raise ValueError('Classifier compile metadata directory is required')
    roi_info_path = Path(roi_compile_job) / 'model_info.json'
    main_info, roi_info = json.loads(main_info_path.read_bytes()), json.loads(roi_info_path.read_bytes())
    if sha(main_info_path) != staging['model_info_sha256'] or main_info['sha256'] != main_deployment['model_sha256'] or roi_info['sha256'] != roi_deployment['model_sha256']:
        raise ValueError('Actual compiled metadata identity changed')
    annotations = args.data / 'instances_val.json' if args.data else None
    benchmark_groups = []
    if args.data:
        doc = json.loads(annotations.read_bytes())
        prepared_rows=[(row,args.data/row['file_name'])for row in doc['images']]
    else:
        inventory=json.loads(args.four_view_inventory.read_bytes())['images']
        grouped=collections.defaultdict(list)
        for row in inventory:
            if row['session']in ['outdoor_leaf','outdoor_water']:
                grouped[Path(row['file_name']).stem.rsplit('_',1)[0]].append(row)
        prepared_rows=[]
        for identity,images in sorted(grouped.items()):
            if len(images)!=4 or {row['camera']for row in images}!={'front','left','right','rear'}:
                raise ValueError('Incomplete saved four-view group')
            by_camera={row['camera']:row for row in images}
            for camera in ['front','left','right','rear']:
                row=dict(by_camera[camera],group=identity)
                prepared_rows.append((row,args.four_view_inventory.parent/row['file_name']))
            benchmark_groups.append(identity)
    output = args.output.resolve()
    output.mkdir(parents=True, exist_ok=False)
    (output / 'source.py').write_bytes(Path(__file__).read_bytes())
    rows, digest = [], hashlib.sha256()
    with (output / 'inputs.encoded').open('wb') as stream:
        for row,path in prepared_rows:
            encoded = path.read_bytes()
            source_sha=sha(path)
            if args.four_view_inventory:
                if source_sha!=row['sha256']:
                    raise ValueError('Recorded source image changed')
                image=cv2.imdecode(np.frombuffer(encoded,np.uint8),cv2.IMREAD_COLOR)
                if image is None:raise ValueError('Invalid recorded image')
                ok,jpeg=cv2.imencode('.jpg',image,[cv2.IMWRITE_JPEG_QUALITY,94])
                if not ok:raise ValueError('Camera-protocol JPEG encode failed')
                encoded=jpeg.tobytes();row=dict(row,width=image.shape[1],height=image.shape[0])
            digest.update(encoded)
            stream.write(encoded)
            rows.append(dict(file_name=row['file_name'], image_sha256=hashlib.sha256(encoded).hexdigest(), encoded_bytes=len(encoded),
                width=row['width'], height=row['height'],source_image_sha256=source_sha,group=row.get('group'),camera=row.get('camera')))
    job = dict(main_deployment=main_deployment, refiner_deployment=roi_deployment, images=rows,
        minimum_original_confidence=args.original_gate, maximum_rois=args.maximum_rois,
        annotation_sha256=sha(annotations)if annotations else None, main_only=args.main_only,
        refiner_classes=args.refiner_classes, result_encoding='gzip' if args.refiner_classes == 6 else 'plain',
        input_transport='streamed_original_encoded_images'if args.data else'saved_four_view_jpeg94_camera_protocol')
    (output / 'job.json').write_text(json.dumps(job, indent=2))
    ssh = ['ssh', '-T', '-o', 'BatchMode=yes', '-o', 'ConnectTimeout=5', 'root@192.168.10.100']
    def remote(values, **kwargs):
        return subprocess.run(ssh + [shlex.join(list(map(str, values)))], check=True, timeout=240, **kwargs)
    with (WORK / 'offline_board_validation.lock').open('a') as lock:
        fcntl.flock(lock, fcntl.LOCK_EX)
        expected = {deployment['model']: deployment['model_sha256'] for deployment in [main_deployment, roi_deployment]}
        if main_deployment['library'] != roi_deployment['library']:
            raise ValueError('This controlled run uses the same verified runtime for both models')
        expected[main_deployment['library']] = main_deployment['library_sha256']
        actual = remote(['sha256sum', *expected], capture_output=True, text=True).stdout
        if {line.split()[1]: line.split()[0] for line in actual.splitlines()} != expected:
            raise ValueError('Board model bytes changed')
        board = remote(['mktemp', '-d', args.board_root + '/fcos-cascade-XXXXXXXX'], capture_output=True, text=True).stdout.strip()
        if not re.fullmatch(r'(?:/map/conbine_navigation|/tmp)/fcos-cascade-[A-Za-z0-9]+', board):
            raise ValueError('Unexpected private output directory')
        files = {'job.json': output / 'job.json', 'worker.py': Path(__file__).with_name('fcos_cascade_worker.py'),
            'fcos_cascade_ops.py': helper, 'native_tensor.py': ROOT / 'distribution/j6m_bpu_navigation/tools/native_tensor.py',
            'six_cascade_ops.py': Path(__file__).with_name('six_cascade_ops.py'),
            'fcos_tensor.py': ROOT / 'distribution/j6m_bpu_navigation/surround/fcos_tensor.py',
            'fcos_decode.py': ROOT / 'distribution/j6m_bpu_navigation/surround/fcos_decode.py'}
        for name, path in files.items():
            subprocess.run(['scp', '-q', str(path), 'root@192.168.10.100:' + board + '/' + name], check=True, timeout=60)
        uploaded = remote(['sha256sum', *[board + '/' + name for name in files]], capture_output=True, text=True).stdout
        if {line.split()[1]: line.split()[0] for line in uploaded.splitlines()} != {board + '/' + name: sha(path) for name, path in files.items()}:
            raise ValueError('Uploaded worker/geometry source differs')
        command = ['flock', '-n', '/map/robot_j6m_navigation_20260907/bpu_lab_20260905/preview_worker.lock', 'env',
            'LD_LIBRARY_PATH=' + main_deployment['runtime_library_path'] + ':/usr/hobot/lib',
            'PYTHONPATH=' + board + ':/map/robot_j6m_navigation_20260907/bpu_lab_20260905/vendor/python311:/map/j6m-dev-b/vision-bpu/conversion_runs/20261019_j4liv6zx/deps',
            'OPENBLAS_NUM_THREADS=1', 'OMP_NUM_THREADS=1', 'PYTHONDONTWRITEBYTECODE=1',
            'python3', board + '/worker.py', '--root', board]
        started = time.monotonic()
        with (output / 'worker.log').open('w') as log, (output / 'inputs.encoded').open('rb') as stream:
            remote(command, stdin=stream, stdout=log, stderr=subprocess.STDOUT)
        board_call_seconds = time.monotonic() - started
        result_name = 'cascade_results.json.gz' if args.refiner_classes == 6 else 'cascade_results.json'
        subprocess.run(['scp', '-q', 'root@192.168.10.100:' + board + '/' + result_name, str(output)], check=True, timeout=60)
        if args.refiner_classes == 6:
            with gzip.open(str(output / result_name), 'rb') as stream:
                (output / 'cascade_results.json').write_bytes(stream.read())
    actual = json.loads((output / 'cascade_results.json').read_bytes())
    if actual['cpu_environment']['opencv'] != proof['environment']['opencv']:
        raise ValueError('Actual board crop/resize OpenCV differs from pixel-equivalence reference')
    if actual['main_model_sha256'] != main_deployment['model_sha256'] or actual['refiner_model_sha256'] != roi_deployment['model_sha256'] or len(actual['frames']) != len(rows):
        raise ValueError('Actual complete pipeline model/result count differs')
    for frame, row in zip(actual['frames'], rows):
        if frame['file_name'] != row['file_name'] or frame['source_image_sha256'] != row['image_sha256']:
            raise ValueError('Actual source image identity changed')
    original, refined = [frame['original'] for frame in actual['frames']], [frame['refined'] for frame in actual['frames']]
    (output / 'base_predictions.json').write_text(json.dumps(original))
    (output / 'predictions.json').write_text(json.dumps(refined))
    if args.four_view_inventory:
        groups=[]
        for first,identity in enumerate(benchmark_groups):
            frames=actual['frames'][first*4:first*4+4]
            groups.append(dict(identity=identity,source_images=rows[first*4:first*4+4],
                saved_processing_ms=sum(frame['timing']['total_saved_frame_ms']for frame in frames),
                streamed_processing_ms=sum(frame['timing']['total_streamed_frame_ms']for frame in frames),
                rois=sum(len(frame['rois'])for frame in frames),
                summed_bpu_vendor_ms=sum(frame['timing']['sum_actual_bpu_vendor_ms']for frame in frames)))
        report=dict(groups=len(groups),samples=groups,main_only=args.main_only,maximum_rois=args.maximum_rois,refiner_classes=args.refiner_classes,
            main_model_sha256=actual['main_model_sha256'],refiner_model_sha256=actual['refiner_model_sha256'],
            main_device_counts=main_info['graphs'][0]['device_counts'],refiner_device_counts=roi_info['graphs'][0]['device_counts'],
            board_call_seconds=board_call_seconds,groups_per_board_call_s=len(groups)/board_call_seconds,
            processing_groups_per_s=1000*len(groups)/sum(row['saved_processing_ms']for row in groups),
            streamed_groups_per_s=1000*len(groups)/sum(row['streamed_processing_ms']for row in groups),
            group_processing_ms=distribution([row['saved_processing_ms']for row in groups]),
            group_streamed_ms=distribution([row['streamed_processing_ms']for row in groups]),
            per_frame_bpu_vendor_ms=distribution([frame['timing']['sum_actual_bpu_vendor_ms']for frame in actual['frames']]),
            cpu_environment=actual['cpu_environment'],host_encoder_opencv=cv2.__version__,cpu_preprocess_workers=1,
            inventory_sha256=sha(args.four_view_inventory),input_stream_sha256=digest.hexdigest(),
            source_sha256={name:sha(path)for name,path in files.items()},board_directory=board,
            scope='Actual sequential four-view saved JPEG94 protocol processing with both BPU models resident. Processing includes CPU decode/crop and all selected learned tasks; streamed timings also include input waits/hash. Whole-call throughput includes SSH/model-load/warmup. No exposure synchronization/live capture/TF/map/ROS/vehicle operation or vehicle accuracy labels.')
        (output/'benchmark.json').write_text(json.dumps(report,indent=2))
        print(json.dumps({key:report[key]for key in ['groups','main_only','processing_groups_per_s','streamed_groups_per_s','groups_per_board_call_s','group_processing_ms','per_frame_bpu_vendor_ms']}),flush=True)
        return
    for name, predictions in [('base', 'base_predictions.json'), ('cascade', 'predictions.json')]:
        with (output / ('coco_' + name + '.log')).open('w') as log:
            subprocess.run([sys.executable, str(Path(__file__).with_name('audit_operating_points.py')),
                '--annotations', str(annotations), '--predictions', str(output / predictions),
                '--output', str(output / ('coco_' + name + '.json'))], check=True, stdout=log, stderr=subprocess.STDOUT)
    reference_proof = None
    if args.main_reference:
        reference = json.loads((args.main_reference / 'comparison.json').read_bytes())
        reference_results = json.loads((args.main_reference / 'bpu_results.json').read_bytes())
        reference_job = json.loads((args.main_reference / 'job.json').read_bytes())
        if reference['hbm_sha256'] != main_deployment['model_sha256'] or reference['annotations_sha256'] != sha(annotations):
            raise ValueError('Main reference model or fixed val differs')
        if original != reference_results['predictions']:
            raise ValueError('Actual first-stage detections differ from saved same-model reference')
        if any(frame['main_nv12_sha256'] != row['nv12_sha256'] for frame, row in zip(actual['frames'], reference_job['images'])):
            raise ValueError('Actual main preprocessing changed')
        reference_proof = dict(exact_main_detections=True, all_main_nv12_sha256_exact=True,
            source=str(args.main_reference.resolve()), comparison_sha256=sha(args.main_reference / 'comparison.json'))
    base_coco = json.loads((output / 'coco_base.json').read_bytes())
    refined_coco = json.loads((output / 'coco_cascade.json').read_bytes())
    report = dict(images=len(rows), actual_rois=sum(len(frame['rois']) for frame in actual['frames']),
        base_ap50={key: value['coco_ap50'] for key, value in base_coco['per_class'].items()},
        cascade_ap50={key: value['coco_ap50'] for key, value in refined_coco['per_class'].items()},
        actual_saved_frame_ms={key: distribution([frame['timing'][key] for frame in actual['frames']]) for key in actual['frames'][0]['timing']},
        main_device_counts=main_info['graphs'][0]['device_counts'], refiner_device_counts=roi_info['graphs'][0]['device_counts'],
        actual_main_model_sha256=actual['main_model_sha256'], actual_refiner_model_sha256=actual['refiner_model_sha256'],
        main_profile_sha256=sha(args.main_profile), refiner_controller_sha256=sha(args.refiner_controller),
        cpu_environment=actual['cpu_environment'], input_size=actual['input_size'],
        minimum_original_confidence=args.original_gate, maximum_rois=args.maximum_rois,
        refiner_classes=args.refiner_classes,
        annotations_sha256=sha(annotations), data_manifest_sha256=sha(args.data / 'manifest.json'),
        encoded_input_stream_sha256=digest.hexdigest(), main_reference_proof=reference_proof,
        worker_source_sha256={name: sha(path) for name, path in files.items()}, board_directory=board,
        board_call_seconds=board_call_seconds,
        scope='Actual complete learned FCOS+ROI pipeline on J6M BPU; CPU only encoded-image decode, NV12/crop geometry, raw-output decoding and softmax. Fixed val, no final test/ROS/cameras/TF/map or vehicle control. Saved-frame times exclude capture and network input waits.')
    (output / 'comparison.json').write_text(json.dumps(report, indent=2))
    print(json.dumps({key: report[key] for key in ['images', 'actual_rois', 'base_ap50', 'cascade_ap50', 'actual_saved_frame_ms']}), flush=True)


if __name__ == '__main__':
    main()

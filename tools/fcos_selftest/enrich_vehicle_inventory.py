#!/usr/bin/env python3
"""Recover original per-camera timing/calibration, without inventing sync/GT."""
import argparse
import collections
import hashlib
import json
from pathlib import Path
import struct

import numpy as np
import rosbag
import rospy


def main():
    p=argparse.ArgumentParser();p.add_argument('--inventory',type=Path,required=True);p.add_argument('--output',type=Path,required=True);args=p.parse_args()
    if args.output.exists():raise ValueError('Preserve previous timing evidence')
    inventory=json.loads(args.inventory.read_text());groups=collections.defaultdict(list)
    for row in inventory['images']:groups[(row['source_bag'],row['source_packet_sha256'],row['stamp_recorded_s'])].append(row)
    by_bag=collections.defaultdict(list)
    for key,rows in groups.items():by_bag[key[0]].append((key,rows))
    recovered=[];front_snapshot_age=[];receive_spans=[]
    for path,items in by_bag.items():
        with rosbag.Bag(path)as bag:
            for (path,digest,recorded),rows in items:
                matched=None
                for _,message,stamp in bag.read_messages(topics=['/experiment/http/views'],start_time=rospy.Time.from_sec(recorded-.002),end_time=rospy.Time.from_sec(recorded+.002)):
                    payload=bytes(message.data)
                    if hashlib.sha256(payload).hexdigest()==digest:matched=(payload,stamp);break
                if matched is None:raise ValueError('Original packet not found at the recorded timestamp')
                payload,stamp=matched;magic,n,body=struct.unpack('!4sII',payload[:12]);header=json.loads(payload[12:12+n])
                if magic!=b'MV01'or len(payload)!=12+n+body:raise ValueError('Invalid MV01')
                ground=payload[12+n:12+n+header['ground_bytes']];magic,gn,gb=struct.unpack('!4sII',ground[:12]);meta=json.loads(ground[12:12+gn])
                if magic!=b'BG01'or len(ground)!=12+gn+gb:raise ValueError('Invalid BG01')
                sources=meta['sources'];camera_rows=[]
                for row in rows:
                    view=next(v for v in header['views']if v['camera']==row['camera'])
                    if view['sha256']!=row['sha256']:raise ValueError('Image/metadata identity mismatch')
                    source=sources[row['camera']];capture=source.get('source_stamp_ns')
                    # ISX vendor counter is retained, never relabeled as epoch time.
                    if row['camera']!='front'or source.get('clock_domain')!='ZED SDK UNIX nanoseconds':capture=None
                    camera_rows.append(dict(file_name=row['file_name'],sha256=row['sha256'],camera=row['camera'],source=source,
                        image_capture_epoch_ns=capture,capture_epoch_available=capture is not None,capture_epoch_independently_verified=False,
                        recorder_stamp_ns=stamp.to_nsec(),annotation_status='unlabeled',metric_ground_truth_available=False))
                    if capture is not None:front_snapshot_age.append((meta['at_epoch_ns']-capture)/1e6)
                receive_spans.append(meta['source_receive_span_ms'])
                calibration={k:meta[k]for k in ('config_sha256','T_ground_from_upright_optical','projection_intrinsics','camera_image_sizes','vehicle_image_masks','camera_exclusion_polygons','ground_plane','pose_source')if k in meta}
                recovered.append(dict(source_packet_sha256=digest,session=rows[0]['session'],fusion_session=meta['fusion_session'],fusion_sequence=meta['fusion_sequence'],
                    source_bag=path,source_selection=meta['source_selection'],source_exposure_synchronized=meta['source_exposure_synchronized'],
                    fusion_snapshot_epoch_ns=meta['at_epoch_ns'],source_receive_span_ms=meta['source_receive_span_ms'],calibration=calibration,images=camera_rows))
        print('Recovered '+str(len(items))+' packets from '+Path(path).name,flush=True)
    report=dict(inventory_sha256=hashlib.sha256(args.inventory.read_bytes()).hexdigest(),groups=recovered,
        summary=dict(frame_sets=len(recovered),image_count=sum(len(g['images'])for g in recovered),
            exposure_synchronized_sets=sum(bool(g['source_exposure_synchronized'])for g in recovered),
            front_capture_to_bev_snapshot_ms=dict(median=float(np.median(front_snapshot_age)),p95=float(np.percentile(front_snapshot_age,95))),
            receive_span_ms=dict(median=float(np.median(receive_spans)),p95=float(np.percentile(receive_spans,95)))),
        caveats=['These are co-recorded latest-view sets, not verified exposure-synchronized four-view samples.',
            'ISX raw counters lack verified epoch mapping in these recordings. Recorder/receipt time is not exposure time.',
            'Front timing uses the recorded SDK UNIX timestamp; clock accuracy is not independently proved by this extraction.',
            'Snapshot age excludes detector/TF/map publication and cannot be reported as end-to-end map latency.',
            'Calibration is recovered as originally configured, not a new joint calibration or independent metric ground truth.'])
    args.output.write_text(json.dumps(report,ensure_ascii=False,indent=2));print(json.dumps(report['summary']),flush=True)


if __name__=='__main__':main()

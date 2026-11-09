#!/usr/bin/env python3
"""Prepare blank vehicle labels/metric truth tables from recovered metadata."""
import argparse
import csv
import hashlib
import json
from pathlib import Path


def write_csv(path,fields,rows):
    with path.open('w',encoding='utf-8-sig',newline='')as stream:
        writer=csv.DictWriter(stream,fieldnames=fields);writer.writeheader();writer.writerows(rows)


def main():
    p=argparse.ArgumentParser();p.add_argument('--timing',type=Path,required=True);p.add_argument('--output',type=Path,required=True);args=p.parse_args()
    timing=json.loads(args.timing.read_text());out=args.output.resolve();out.mkdir(parents=True,exist_ok=False)
    fields=['image_file_name','session','camera','annotation_status','class_name','object_id','xmin','ymin','xmax','ymax',
        'x_base_true_m','y_base_true_m','truth_measurement_method','image_capture_epoch_ns','clock_domain','recorder_stamp_ns','image_sha256','evaluation_role']
    rows=[]
    for group in timing['groups']:
        for image in group['images']:
            r=dict(image_file_name=image['file_name'],session=group['session'],camera=image['camera'],annotation_status='unlabeled',
                image_capture_epoch_ns=image['image_capture_epoch_ns']or'',clock_domain=image['source']['clock_domain'],
                recorder_stamp_ns=image['recorder_stamp_ns'],image_sha256=image['sha256'],
                evaluation_role='independent_test_candidate_unlabeled'if group['session']=='indoor_spot'else'calibration_session_not_independent_test')
            rows.append(r)
    write_csv(out/'object_annotations_and_truth.csv',fields,rows)
    fields=['camera','purpose','point_id','image_file_name','u_px','v_px','x_base_true_m','y_base_true_m','measurement_method']
    points=[dict(camera=camera,purpose='calibration'if i<8 else'independent_check',point_id=camera+'_%02d'%i)
        for camera in ['front','left','right','rear']for i in range(12)]
    write_csv(out/'ground_correspondences.csv',fields,points)
    metadata=dict(schema='fcos.vehicle.annotation_kit.v1',training_eligible=False,labels_complete=False,metric_ground_truth_complete=False,
        source_timing=str(args.timing.resolve()),source_timing_sha256=hashlib.sha256(args.timing.read_bytes()).hexdigest(),
        allowed_classes=['cigarette','paper','leaf','stone','bottle','person'],trash_classes=['cigarette','paper','leaf','stone','bottle'],
        image_directory='../vehicle_review',coordinate_convention='base_link XY in metres: x forward, y left; origin is the chassis/LiDAR/BEV XY center',
        note='Blank cells mean unknown/unlabeled, never a negative image. Multiple objects require multiple rows. Do not fill true XY with model projections. Recorder time is not exposure time.')
    (out/'kit.json').write_text(json.dumps(metadata,indent=2))
    (out/'填写说明.txt').write_text('类别：cigarette烟头、paper纸屑、leaf落叶、stone碎石、bottle塑料饮料瓶、person行人。行人不作为垃圾。\n'
        '一张图有多件物体时复制该图行并逐物体填写；尚未标注的空行不代表没有垃圾。\n'
        '同一实物跨相机和跨帧保留同一个object_id。像素框以原始文件尺寸为准。\n'
        'x_base_true_m/y_base_true_m填写独立实测米制位置，x朝前、y朝左，原点为底盘中心的地面投影。\n'
        'ground_correspondences.csv中calibration点用于校准，independent_check点留作检验，不用检验点调参数。\n'
        '室内整场未用于本次量化校准，保留作独立验收候选；室外叶/水记录已部分用于量化校准。\n'
        '图像采集时间与录包时间分列。ISX的采集epoch时间空缺表示尚无经验证的时钟映射。\n',encoding='utf-8-sig')
    print(json.dumps(dict(image_rows=len(rows),ground_point_rows=len(points),output=str(out))),flush=True)


if __name__=='__main__':main()

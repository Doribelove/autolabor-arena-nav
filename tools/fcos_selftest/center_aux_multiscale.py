"""Paired actual-image scales, with homogeneous batches and unchanged val."""
import hashlib
import json

import numpy as np
import torch
from torch.utils.data import Dataset, DataLoader, WeightedRandomSampler

from native_center_aux import make_targets


def sha(path):
    return hashlib.sha256(path.read_bytes()).hexdigest()


class ScaledFeatures(Dataset):
    def __init__(self, root, records, size):
        self.root, self.records, self.size = root, records, size

    def __len__(self):
        return len(self.records)

    def __getitem__(self, index):
        row = self.records[index]
        saved = np.load(self.root / row['feature_file'])
        target = make_targets(row['boxes_model'], row['classes'], row['supervised'], self.size, valid_size=row['valid_size'])
        return dict(low=torch.from_numpy(saved['low']), high=torch.from_numpy(saved['high']), index=index,
            **{name: target[name] for name in ['heatmap', 'known', 'offset', 'log_size', 'regression']})


class AlternatingBatches:
    def __init__(self, loaders):
        self.loaders = loaders

    def __iter__(self):
        for pair in zip(*self.loaders):
            yield from pair

    def __len__(self):
        return sum(len(value) for value in self.loaders)


def make_loader(main_root, main_records, small_root, samples, batch_size, workers):
    if samples % (2 * batch_size):
        raise ValueError('Balanced two-scale samples must be divisible by twice the batch size')
    primary = json.loads((main_root / 'contract.json').read_bytes())
    manifest = json.loads((small_root / 'manifest.json').read_bytes())
    contract = json.loads((small_root / 'contract.json').read_bytes())
    if (manifest['status'] != 'complete' or manifest['input_size'] != 640 or not manifest['train_only']
            or manifest['validation_images'] != 0 or manifest['validation_inputs_and_original_detections_exact'] is not None
            or manifest['contract_sha256'] != sha(small_root / 'contract.json')
            or manifest['index_sha256'] != sha(small_root / 'index.jsonl')):
        raise ValueError('Actual completed640 training-only augmentation cache required')
    if primary['checkpoint_sha256'] != contract['checkpoint_sha256'] or primary['data_manifest_sha256'] != contract['data_manifest_sha256']:
        raise ValueError('Paired scales must use identical source data and frozen model')
    verification = small_root / 'paired_scale_verification.json'
    if not json.loads(verification.read_bytes())['passed']:
        raise ValueError('Source-coordinate and native-pixel scale verification required')
    small_records = [json.loads(line) for line in (small_root / 'index.jsonl').read_text().splitlines()]
    if len(small_records) != len(main_records):
        raise ValueError('Paired train photo counts differ')
    for large, small in zip(main_records, small_records):
        if any(large[name] != small[name] for name in ['file_name', 'image_sha256', 'classes', 'supervised']):
            raise ValueError('Training source identity or class labels differ across scales')
        if sha(small_root / small['feature_file']) != small['feature_sha256']:
            raise ValueError('Actual640 feature file changed')
    loaders, counts_by_scale = [], {}
    for root, records, size in [(main_root, main_records, 1280), (small_root, small_records, 640)]:
        presence = [np.asarray(row['small_positive_counts']) > 0 for row in records]
        counts = np.asarray(presence).sum(0)
        negatives = sum(not value.any() for value in presence)
        weights = [sum(3. / max(1, counts[c]) for c in [0, 1] if value[c])
            if value.any() else 1. / max(1, negatives) for value in presence]
        sampler = WeightedRandomSampler(weights, samples // 2, replacement=True)
        loaders.append(DataLoader(ScaledFeatures(root, records, size), batch_size=batch_size,
            sampler=sampler, num_workers=workers, pin_memory=True))
        counts_by_scale[str(size)] = counts.tolist()
    return AlternatingBatches(loaders), dict(cache=str(small_root.resolve()),
        manifest_sha256=sha(small_root / 'manifest.json'), paired_source_proof_sha256=sha(verification),
        train_source_images=len(small_records), samples_per_scale=samples // 2,
        small_positive_photo_counts=counts_by_scale,
        scope='Actual image640/1280 features alternate as complete homogeneous batches. Same source images/classes/boxes; fixed1280 validation only, no new evaluation images.')

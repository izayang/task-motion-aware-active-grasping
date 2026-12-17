"""Export small, auditable numeric results; videos stay outside version control."""
import hashlib
import json
from pathlib import Path
import shutil

ROOT = Path(__file__).resolve().parents[1]
ROUNDS = [
    ('round1', 'observed_motion_20261118/paired_66', 'controlled'),
    ('round2', 'table_candidate_repair_20261119/paired_44', 'proposal'),
    ('round3', 'combined_grasp_repair_20261119/paired_44', 'combined'),
]


def write(path, value):
    path.write_text(json.dumps(value, ensure_ascii=False, indent=2)+'\n')


def main():
    results = ROOT/'results/development/approach_repair_20261119'
    inventory = []
    fields = ('global_trial', 'ablation_arm', 'object_id', 'object_name', 'scene_id',
        'part_task', 'part_task_name', 'allowed_parts', 'repeat', 'backend_seed',
        'physical_success', 'primary_part_success', 'total_task_s', 'vgn_calls',
        'official', 'primary_contact_audit', 'failure_reason')
    for name, relative, prefix in ROUNDS:
        source = ROOT/'outputs'/relative
        dest = results/name
        dest.mkdir(parents=True, exist_ok=True)
        rows = json.loads((source/'analysis/records.json').read_text())
        write(dest/'records_compact.json', [{k:r[k] for k in fields if k in r} for r in rows])
        files = [source/n for n in ('experiment_plan.json', 'protocol.json',
            'evaluation_protocol.json', 'scene_initialization.jsonl', 'registered_source.zip')]
        files += [source/'analysis'/n for n in (
            'execution_stage_audit.json', 'target_motion_audit.json', 'disturbance_review.json',
            prefix+'_report.md', prefix+'_summary.json', 'proposal_comparison.json')]
        for path in files:
            if path.exists():
                shutil.copy2(path, dest/path.name)
        inventory.append(dict(round=name, local_source='outputs/'+relative,
            trials=len(rows),
            full_records_sha256=hashlib.sha256((source/'analysis/records.json').read_bytes()).hexdigest(),
            source_snapshot_sha256=hashlib.sha256((dest/'registered_source.zip').read_bytes()).hexdigest()))
    write(results/'export_manifest.json', dict(rounds=inventory,
        compact_record_fields=list(fields),
        note='Original registered plans/protocols retain workstation paths as historical provenance. Re-register via the documented prepare scripts to run on another checkout; do not execute archived absolute paths. Raw RGB-D and physics recordings stay in local outputs. Compact records are projections, not new outcomes.'))
    print('Exported', sum(x['trials'] for x in inventory), 'trial records; no videos copied')


if __name__ == '__main__':
    main()

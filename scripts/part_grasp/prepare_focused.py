"""Register the four-stage efficiency ablation and freeze its evaluation rule."""
import argparse,hashlib,json,subprocess,sys
from pathlib import Path

METHODS=['gg_contact_support_best_nomap','gg_contact_support_best_fast_nomap',
         'gg_focus_support_best_fast_nomap','gg_path_support_best_fast_nomap']


def main():
    ap=argparse.ArgumentParser();ap.add_argument('--output',type=Path,required=True)
    ap.add_argument('--repeats',type=int,default=2);ap.add_argument('--seed',type=int,default=2026111812)
    args=ap.parse_args();out=args.output.resolve()
    subprocess.run([sys.executable,str(Path(__file__).with_name('prepare_graspgen.py')),
        '--output',str(out),'--methods',*METHODS,'--repeats',str(args.repeats),
        '--seed',str(args.seed),'--finger-contact-guard'],check=True)
    metric=dict(frozen_before_batch=True,
        primary='stable lift AND each finger at each final audit frame has at least 80% recorded normal contact force on requested parts',
        mapping_tolerance_m=.005,minimum_force_fraction=.8,
        audit_scope='last 30 physics frames / 0.5 seconds of successful lift',
        rationale='User permits secondary contact; prior geometry audit found 3.3-4.6 mm visual/collision mismatch in valid cup-wall contacts. Same operational rule applies to every arm.',
        caveat='Engineering operational definition, not a calibrated universal manipulation metric. Normal-force fraction is not gravity support fraction.',
        separately_report=['stable pickup','legacy all-contacts 3 mm metric','5 mm all-contacts metric',
            '50% and 90% force-fraction sensitivity','phase-separated unintended environment contacts'],
        time_metrics=['all-attempt mean (includes failures)','matched jointly successful completion time',
            'success within 20/30/45/60 seconds','observation frames','view decisions','compute and path cost'],
        scope='Fixed development objects and layouts; randomized method order within each condition; not held-out generalization')
    (out/'evaluation_protocol.json').write_text(json.dumps(metric,ensure_ascii=False,indent=2)+'\n')
    protocol=json.loads((out/'protocol.json').read_text())
    protocol['evaluation_protocol_sha256']=hashlib.sha256((out/'evaluation_protocol.json').read_bytes()).hexdigest()
    (out/'protocol.json').write_text(json.dumps(protocol,indent=2)+'\n')
    print('Frozen evaluation and registered four-arm batch',out)


if __name__=='__main__':main()

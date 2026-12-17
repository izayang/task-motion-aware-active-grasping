"""Export the completed 2026-11-26 analysis; never rerun or select simulations.

Requires the original local study directory, including its completed analysis.
The portable JSON export preserves all 1600 outcomes but omits frame trajectories.
"""
import argparse
import hashlib
import json
from pathlib import Path
import shutil
import statistics


ROOT = Path(__file__).resolve().parents[2]
METHODS = ['geometry', 'region', 'focused', 'coupled']
NAMES = dict(geometry='Geometry NBV', region='Task region NBV',
             focused='Focused (uncoupled)', coupled='Original coupled policy')
CASE_FIELDS = '''case_id method object_id part_task part_label band obstacle_count
obstacle_layout case_origin physical_success official_result failure_reason accepted
search_time_s grasp_time_s total_time_s observation_camera_m observation_joint_rad
execution_joint_rad total_joint_rad stages_reached stage_motion view_commands
integrated_frames physical_audit physics_sha256 initial_coverage final_coverage
coverage_gain coverage_at_m maximum_depth_pose_alignment_s'''.split()


def read(path):
    return json.loads(path.read_text())


def sha(path):
    digest = hashlib.sha256()
    with path.open('rb') as stream:
        for chunk in iter(lambda: stream.read(1024 * 1024), b''):
            digest.update(chunk)
    return digest.hexdigest()


def write(path, data):
    path.write_text(json.dumps(data, ensure_ascii=False, indent=2) + '\n')


def table(headers, rows):
    return '\n'.join(['| ' + ' | '.join(headers) + ' |',
                      '| ' + ' | '.join(['---'] * len(headers)) + ' |'] +
                     ['| ' + ' | '.join(map(str, row)) + ' |' for row in rows])


def report(summaries, pairs, funnel):
    text = ['# Four view scores and one backend on 400 scenes',
            '1600 trials completed, 400 per arm. View code at `da3dd2d`, All arms share one registered backend. The default is **focused focused information without observation-action coupling**.This differs from the earlier `a6c841d` frozen system and excludes the subsequent 150-trial development pilot.',
            '## Metric definitions',
            '- The primary endpoint is stable pickup. Screen contact is logged separately. Online part constraints apply without an independent part audit.\n'
            '- For each method, successful trials contribute `search_time + grasp_time`, excluding resets and failures. Motion uses the same subset. Matched successes appear separately.\n'
            '- Camera travel is measured during observation. Joint travel sums consecutive L2 differences across seven joints in radians. It does not measure energy.\n'
            '- An execution event marks entry. Time to entry includes sensing, observation and checks and contributes to total time.',
            '## Success, time and motion']
    rows = []
    for method in METHODS:
        s = summaries[method]
        lo, hi = s['success_wilson95']
        rows.append([NAMES[method], f"{s['pickups']}/400 ({100*s['success_rate']:.2f}%)",
                     f'{100*lo:.2f}–{100*hi:.2f}%',
                     f"{s['successful_time_s']['mean']:.2f}",
                     f"{s['successful_time_s']['median']:.2f}",
                     f"{s['successful_time_s']['p90']:.2f}",
                     f"{s['successful_observation_m']['mean']:.3f}",
                     f"{s['successful_total_joint_rad']['mean']:.3f}"])
    text += [table(['Method', 'Pickup/400', '95% Wilson CI', 'Mean/s', 'Median/s', 'P90/s',
                    'Camera path/m', 'Total joint travel/rad'], rows)]
    text += [table(['Method', 'Search on success/s', 'Grasp on success/s', 'Camera joint travel/rad', 'Execution joint travel/rad'],
                   [[NAMES[m]] + [f"{summaries[m][key]['mean']:.3f}" for key in
                     ['successful_search_time_s', 'successful_grasp_time_s',
                      'successful_observation_joint_rad', 'successful_execution_joint_rad']]
                    for m in METHODS])]
    text += ['## Execution funnel',
             table(['Method', 'Entered execution', 'Failed before entry', 'Failed after entry', 'Pickup rate after entry', 'Mean time to entry/s'],
                   [[NAMES[m], funnel[m]['entered_execution'], funnel[m]['failures_before_execution'],
                     funnel[m]['failures_after_execution_entry'],
                     f"{100*funnel[m]['physical_success_given_execution']:.2f}%",
                     f"{summaries[m]['first_accepted_search_time_s']['mean']:.2f}"] for m in METHODS]),
             'The last column includes every attempt that entered execution, including subsequent failures.',
             table(['Method', '10s to entry/400', '15s to entry/400', '20s to entry/400', '20s to pickup/400',
                    '30s to pickup/400', '≤0.75m with pickup/400', 'Single view command and pickup/400'],
                   [[NAMES[m]] + [summaries[m]['entered_execution_within_time_s'][str(t)] for t in [10, 15, 20]] +
                    [summaries[m]['success_within_time_s'][str(t)] for t in [20, 30]] +
                    [summaries[m]['success_within_observation_m']['0.75'], summaries[m]['successful_one_view_command']]
                    for m in METHODS]),
             'These cumulative counts describe completed trajectories without hard time or distance limits. One command can produce multiple observations.',
             '![Cumulative time, travel and execution entry](efficiency_curves.png)',
             '## Matched scenes']
    rows = []
    for key in ['geometry__focused', 'region__focused', 'focused__coupled']:
        first, second = key.split('__')
        p = pairs[key]
        lo, hi = p['success_paired_bootstrap95']
        d = p['common_success_total_time_s_difference']
        rows.append([NAMES[first] + ' − ' + NAMES[second],
                     f"{p['first_only_success']} / {p['second_only_success']}",
                     f"{100*p['success_difference']:+.2f} [{100*lo:+.2f}, {100*hi:+.2f}]",
                     p['both_successes'],
                     f"{p['first_common_success_time_s']['mean']:.3f} / {p['second_common_success_time_s']['mean']:.3f}",
                     f"{d['mean']:+.3f} [{d['paired_bootstrap95'][0]:+.3f}, {d['paired_bootstrap95'][1]:+.3f}]"])
    text += [table(['Comparison (first−second)', 'First only/Second only', 'Success rate difference/pp [95%]', 'Shared successes',
                    'Shared success times, first/second/s', 'Paired time difference/s [95%]'], rows),
             'Focused achieved 18, 24 and 20 more pickups than geometry, region and coupling. On shared successes it averaged 0.386 s faster than geometry. The other two paired time intervals included zero. Intervals resample scenes. See all six contrasts, motion differences and two-sided exact McNemar tests in [paired.json](paired.json).These comparisons are exploratory without multiple-testing correction.']
    for key, title in [('object_id', 'By object'), ('part_label', 'By part'),
                       ('band', 'By whole-object occlusion'), ('obstacle_count', 'By occluder count')]:
        groups = summaries['focused']['subgroups'][key]
        rows = []
        for name in groups:
            rows.append([name, groups[name]['n']] +
                        [f"{summaries[m]['subgroups'][key][name]['pickups']} / "
                         f"{summaries[m]['subgroups'][key][name]['successful_time_s']['mean']:.2f}" for m in METHODS])
        text += ['## ' + title, 'Cells report pickups / mean time on successful trials (s).',
                 table(['Breakdown', 'Cases per method'] + [NAMES[m] for m in METHODS], rows)]
    text += ['## Failure details',
             table(['Immediate stop/Execution result'] + [NAMES[m] for m in METHODS],
                   [[reason] + [summaries[m]['failures'].get(reason, 0) for m in METHODS]
                    for reason in sorted({r for s in summaries.values() for r in s['failures']})]),
             'Stop codes describe outcomes. For failure records and physical checks, see [failures.json](failures.json), All 1,600 rows are in [cases.json](cases.json).',
             '## Coverage and obstacle contact',
             table(['Method', 'Initial coverage', 'Final coverage', '0.25m Coverage', '0.5m Coverage', 'Coverage gain/m'],
                   [[NAMES[m], f"{100*summaries[m]['coverage']['initial_coverage']['mean']:.2f}%",
                     f"{100*summaries[m]['coverage']['final_coverage']['mean']:.2f}%",
                     f"{100*summaries[m]['coverage_at_m']['0.25']['mean']:.2f}%",
                     f"{100*summaries[m]['coverage_at_m']['0.5']['mean']:.2f}%",
                     f"{summaries[m]['pooled_new_coverage_per_m']:.3f}"] for m in METHODS]),
             'All 400 attempts contribute. Coverage is area weighted using the entire target part as an offline denominator. The policy sees only observations. Early stops retain their last value. Gain/m divides cumulative gain by camera travel. No coverage errors occurred.',
             table(['Method', 'Observation contact/400', 'Pregrasp contact/Reached stage', 'Approach contact/Reached stage', 'Pickups with obstacle contact'],
                   [[NAMES[m], summaries[m]['stage_contacts']['observation']['contact_episodes']] +
                    [f"{summaries[m]['stage_contacts'][stage]['contact_episodes']}/{summaries[m]['stage_contacts'][stage]['reached_episodes']}"
                     for stage in ['pregrasp', 'approach']] +
                    [summaries[m]['obstacle_contact_and_pickup']['contact_success']] for m in METHODS]),
             'Contacts remain separate from pickup. The same trial can appear in several phases. For force, disturbance and motion by stage, see [summary.json](summary.json).',
             '## Data, versions and scope',
             '- [400 Scenes and reproduction](../../benchmarks/occlusion/README.md) · Light/moderate/Heavy 133/133/134, 20–40%/40–60%/60–80%, Five objects with 80 scenes each and ten parts with 40 each. 2/3 occluders, 200 each. The 100 original and 300 extra scenes retain order, seeds, assets and labels.\n'
             '- [Run order](case_order.json) · [Registration and hashes](provenance.json) · [Runtime validation](validation.json) · [Release settings](release_validation.json) · [Execution funnel](execution_funnel.json).Logs, trajectories and source archives remain in the study workspace. The published per-case metrics summarize those recordings.\n'
             '- The first three variants change information scores on the same executor. Coupling also favors eligible reference grasps. Comparing against the earlier 1,600 trials changes the backend.\n'
             '- 400 scenes expand coverage without repeated tests. Asynchronous simulation and planning vary. These are development objects and layouts.',
             'Focused entered execution 352 times and lost 31 attempts after entry. Gains were larger under heavy occlusion, with three screens and on some small parts. Higher coverage gain per meter is consistent with this pattern but does not isolate any single score term.']
    return '\n\n'.join(text) + '\n'


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--study', type=Path, default=ROOT/'outputs/github_views_new_backend400_20261126')
    parser.add_argument('--output', type=Path, default=ROOT/'results/github_views_new_backend400_20261126')
    args = parser.parse_args()
    study, out = args.study.resolve(), args.output.resolve()
    assert out != study/'results', 'Keep the original analysis unchanged'
    status = read(study/'batch_status.json')
    assert status['completed_trials'] == 1600 and status['analysis_complete']
    data = study/'results'
    summaries, cases = read(data/'summary.json'), read(data/'cases.json')
    pairs, funnel = read(data/'paired.json'), read(data/'execution_funnel.json')
    validation = read(data/'validation.json')
    fixture = read(ROOT/'benchmarks/occlusion/multi400.json')
    order = read(study/'case_order.json')
    assert order == [r['case_id'] for r in fixture['trials']]
    out.mkdir(parents=True, exist_ok=True)
    files = ['summary.json', 'paired.json', 'validation.json', 'execution_funnel.json',
             'coverage_errors.json', 'index.html', 'efficiency_curves.png']
    for name in files:
        shutil.copy2(data/name, out/name)
    for method in METHODS:
        rows = cases[method]
        assert len(rows) == 400 and {r['case_id'] for r in rows} == set(order)
        successes = [r for r in rows if r['physical_success']]
        assert len(successes) == summaries[method]['pickups']
        assert abs(statistics.mean(r['total_time_s'] for r in successes) -
                   summaries[method]['successful_time_s']['mean']) < 1e-9
        assert sha(study/method/'trial_records.json') == validation[method]['records_sha256']
        assert sha(study/method/'protocol.json') == validation[method]['protocol_sha256']
        cases[method] = [{k: r[k] for k in CASE_FIELDS} for r in rows]
    write(out/'cases.json', cases)
    write(out/'failures.json', {m: [r for r in cases[m] if not r['physical_success']] for m in METHODS})
    write(out/'case_order.json', order)
    installation = read(study/'backend_installation.json')
    fair = read(study/'fairness.json')
    provenance = dict(schema_version=1, study='github_views_new_backend400_20261126',
        base_view_commit=installation['head'], default_policy='focused', completed_trials=1600,
        backend_file_sha256=installation['changed'], unchanged_view_files=installation['unchanged_view_files'],
        tested_runtime_source_sha256=fair['source_sha256'],
        fixture_sha256=sha(ROOT/'benchmarks/occlusion/multi400.json'),
        case_order_sha256=sha(study/'case_order.json'),
        original_analysis_sha256={name: sha(data/name) for name in files + ['cases.json', 'failures.json']},
        original_source_restoration=read(study/'source_restoration.json'),
        release_note='Historical restoration above happened after the test; this release intentionally reinstalls its registered backend.',
        raw_records_available_locally=True, exported_case_fields=CASE_FIELDS,
        source_archives_sha256={m: sha(study/m/'registered_source.zip') for m in METHODS},
        runtime_parameters={m: {k: v for k, v in read(study/m/'experiment_plan.json')['trials'][0].items()
                               if k in read(ROOT/'cfg/contact_regions/approach_repair.json')['runtime_overrides']}
                            for m in METHODS})
    write(out/'provenance.json', provenance)
    (out/'README.md').write_text(report(summaries, pairs, funnel))
    print('Exported all 1600 cases, all failures and verified original summaries to', out)


if __name__ == '__main__':
    main()

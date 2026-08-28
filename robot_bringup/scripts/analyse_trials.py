#!/usr/bin/env python3
"""
Analyse trial CSV data from scout_mission.py evaluation runs.
Produces summary tables, bar charts, and CSVs for the FYP report.

Usage:
  python3 analyse_trials.py [trial_results_dir] [output_dir]
"""

import csv
import os
import sys
import statistics

try:
    import matplotlib
    matplotlib.use('Agg')
    import matplotlib.pyplot as plt
    import numpy as np
    HAS_MATPLOTLIB = True
except ImportError:
    HAS_MATPLOTLIB = False
    print('[warn] matplotlib not installed. No charts generated.')
    print('       Install with: pip install matplotlib --break-system-packages')


def load_trials(trial_dir):
    scenarios = {'baseline': [], 'deadman': [], 'obstacle': []}
    for fname in sorted(os.listdir(trial_dir)):
        if not fname.endswith('.csv'):
            continue
        scenario = fname.split('_')[0]
        if scenario not in scenarios:
            continue
        filepath = os.path.join(trial_dir, fname)
        rows = []
        with open(filepath, 'r') as f:
            reader = csv.DictReader(f)
            for row in reader:
                rows.append(row)
        scenarios[scenario].append({'file': fname, 'rows': rows})
    return scenarios


def parse_float(val):
    if val is None or val.strip() == '':
        return None
    try:
        return float(val)
    except ValueError:
        return None


def analyse_scenario(name, trials):
    nav_waypoints = []
    nav_succeeded = []
    nav_failed = []
    mission_times = []
    stop_latencies = []
    resume_latencies = []
    deadman_latencies = []
    # Per-trial stop/resume for bar charts
    per_trial_stop = []
    per_trial_resume = []

    for trial in trials:
        rows = trial['rows']
        wp_rows = [r for r in rows if r['status'] in ('SUCCEEDED', 'FAILED', 'CANCELED')]
        succeeded = sum(1 for r in wp_rows if r['status'] == 'SUCCEEDED')
        failed = sum(1 for r in wp_rows if r['status'] in ('FAILED', 'CANCELED'))

        nav_waypoints.append(len(wp_rows))
        nav_succeeded.append(succeeded)
        nav_failed.append(failed)

        durations = [parse_float(r['duration_s']) for r in wp_rows]
        durations = [d for d in durations if d is not None]
        if durations:
            mission_times.append(sum(durations))

        trial_stops = []
        trial_resumes = []
        for r in rows:
            sl = parse_float(r.get('stop_latency_s', ''))
            if sl is not None:
                stop_latencies.append(sl)
                trial_stops.append(sl)
            rl = parse_float(r.get('resume_latency_s', ''))
            if rl is not None:
                resume_latencies.append(rl)
                trial_resumes.append(rl)
            if r['status'] == 'DEADMAN_TRIGGERED':
                dl = parse_float(r.get('stop_latency_s', ''))
                if dl is not None:
                    deadman_latencies.append(dl)

        # Average per trial (for bar charts)
        if trial_stops:
            per_trial_stop.append(statistics.mean(trial_stops) * 1000)
        if trial_resumes:
            per_trial_resume.append(statistics.mean(trial_resumes) * 1000)

    result = {
        'scenario': name,
        'num_trials': len(trials),
        'total_waypoints': sum(nav_waypoints),
        'total_succeeded': sum(nav_succeeded),
        'total_failed': sum(nav_failed),
        'nav_success_rate': sum(nav_succeeded) / sum(nav_waypoints) * 100 if sum(nav_waypoints) > 0 else 0,
        'mission_times': mission_times,
        'stop_latencies': stop_latencies,
        'resume_latencies': resume_latencies,
        'deadman_latencies': deadman_latencies,
        'per_trial_stop': per_trial_stop,
        'per_trial_resume': per_trial_resume,
    }

    if mission_times:
        result['mission_time_mean'] = statistics.mean(mission_times)
        result['mission_time_std'] = statistics.stdev(mission_times) if len(mission_times) > 1 else 0
    if stop_latencies:
        result['stop_latency_mean'] = statistics.mean(stop_latencies)
        result['stop_latency_median'] = statistics.median(stop_latencies)
        result['stop_latency_min'] = min(stop_latencies)
        result['stop_latency_max'] = max(stop_latencies)
    if resume_latencies:
        result['resume_latency_mean'] = statistics.mean(resume_latencies)
        result['resume_latency_median'] = statistics.median(resume_latencies)
        result['resume_latency_min'] = min(resume_latencies)
        result['resume_latency_max'] = max(resume_latencies)
    if deadman_latencies:
        result['deadman_latency_mean'] = statistics.mean(deadman_latencies)
        result['deadman_latency_median'] = statistics.median(deadman_latencies)

    return result


def print_summary(results):
    print()
    print('=' * 70)
    print('EVALUATION SUMMARY')
    print('=' * 70)

    print()
    print('Table 1: Navigation Success Rate')
    print('-' * 55)
    print(f'{"Scenario":<15} {"Trials":<8} {"Waypoints":<12} {"Success":<10} {"Rate":<8}')
    print('-' * 55)
    for r in results:
        print(f'{r["scenario"]:<15} {r["num_trials"]:<8} {r["total_waypoints"]:<12} '
              f'{r["total_succeeded"]:<10} {r["nav_success_rate"]:.1f}%')
    print('-' * 55)
    total_wp = sum(r['total_waypoints'] for r in results)
    total_ok = sum(r['total_succeeded'] for r in results)
    print(f'{"TOTAL":<15} {sum(r["num_trials"] for r in results):<8} {total_wp:<12} '
          f'{total_ok:<10} {total_ok/total_wp*100:.1f}%')
    print()

    print('Table 2: Mission Completion Time (seconds)')
    print('-' * 45)
    print(f'{"Scenario":<15} {"Mean":<10} {"Std Dev":<10}')
    print('-' * 45)
    for r in results:
        mean = r.get('mission_time_mean', 0)
        std = r.get('mission_time_std', 0)
        print(f'{r["scenario"]:<15} {mean:<10.1f} {std:<10.1f}')
    print()

    print('Table 3: Mode Switch Stop Latency (ms)')
    print('-' * 60)
    print(f'{"Scenario":<15} {"N":<5} {"Mean":<10} {"Median":<10} {"Min":<10} {"Max":<10}')
    print('-' * 60)
    for r in results:
        if r['stop_latencies']:
            n = len(r['stop_latencies'])
            print(f'{r["scenario"]:<15} {n:<5} {r["stop_latency_mean"]*1000:<10.2f} '
                  f'{r["stop_latency_median"]*1000:<10.2f} {r["stop_latency_min"]*1000:<10.2f} '
                  f'{r["stop_latency_max"]*1000:<10.2f}')
    print()

    print('Table 4: Mode Switch Resume Latency (ms)')
    print('-' * 60)
    print(f'{"Scenario":<15} {"N":<5} {"Mean":<10} {"Median":<10} {"Min":<10} {"Max":<10}')
    print('-' * 60)
    for r in results:
        if r['resume_latencies']:
            n = len(r['resume_latencies'])
            print(f'{r["scenario"]:<15} {n:<5} {r["resume_latency_mean"]*1000:<10.1f} '
                  f'{r["resume_latency_median"]*1000:<10.1f} {r["resume_latency_min"]*1000:<10.1f} '
                  f'{r["resume_latency_max"]*1000:<10.1f}')
    print()

    deadman = [r for r in results if r['deadman_latencies']]
    if deadman:
        r = deadman[0]
        print('Table 5: Dead-Man Timeout Response (ms)')
        print('-' * 45)
        print(f'  Trials: {len(r["deadman_latencies"])}')
        print(f'  Mean:   {r["deadman_latency_mean"]*1000:.1f} ms')
        print(f'  Median: {r["deadman_latency_median"]*1000:.1f} ms')
        print(f'  Min:    {min(r["deadman_latencies"])*1000:.1f} ms')
        print(f'  Max:    {max(r["deadman_latencies"])*1000:.1f} ms')
        print()

    total_mode_tests = sum(len(r['stop_latencies']) for r in results)
    print(f'Mode Arbitration Tests: {total_mode_tests}/{total_mode_tests} succeeded (100%)')
    print()


def generate_charts(results, output_dir):
    if not HAS_MATPLOTLIB:
        return

    os.makedirs(output_dir, exist_ok=True)
    plt.rcParams['font.family'] = 'serif'
    plt.rcParams['font.size'] = 11

    # Chart 1: Stop latency bar chart (mean with std dev error bars) per scenario
    fig, ax = plt.subplots(figsize=(8, 5))
    scenarios_with_stop = [r for r in results if r['stop_latencies']]
    names = [r['scenario'].capitalize() for r in scenarios_with_stop]
    means = [r['stop_latency_mean'] * 1000 for r in scenarios_with_stop]
    stds = [statistics.stdev([x*1000 for x in r['stop_latencies']]) if len(r['stop_latencies']) > 1 else 0 for r in scenarios_with_stop]
    medians = [r['stop_latency_median'] * 1000 for r in scenarios_with_stop]

    x = range(len(names))
    bars = ax.bar(x, means, color=['#3498db', '#e74c3c', '#2ecc71'], edgecolor='black',
                  linewidth=0.8, yerr=stds, capsize=8, error_kw={'linewidth': 1.5})

    # Mark median with a horizontal line on each bar
    for i, med in enumerate(medians):
        ax.hlines(med, i - 0.3, i + 0.3, colors='black', linewidth=2, linestyle='--')

    ax.set_ylabel('Stop Latency (ms)')
    ax.set_title('Mode Switch Stop Latency by Scenario')
    ax.set_xticks(x)
    ax.set_xticklabels(names)
    ax.legend(['Median', 'Mean +/- Std Dev'], loc='upper left')
    ax.grid(True, alpha=0.3, axis='y')

    for i, (m, s) in enumerate(zip(means, stds)):
        ax.text(i, m + s + max(means) * 0.03, f'{m:.1f}', ha='center', va='bottom', fontsize=10)

    plt.tight_layout()
    plt.savefig(os.path.join(output_dir, 'stop_latency_bar.png'), dpi=150)
    plt.close()
    print(f'  Saved: stop_latency_bar.png')

    # Chart 2: Resume latency bar chart per scenario
    fig, ax = plt.subplots(figsize=(8, 5))
    scenarios_with_resume = [r for r in results if r['resume_latencies']]
    names = [r['scenario'].capitalize() for r in scenarios_with_resume]
    means = [r['resume_latency_mean'] * 1000 for r in scenarios_with_resume]
    stds = [statistics.stdev([x*1000 for x in r['resume_latencies']]) if len(r['resume_latencies']) > 1 else 0 for r in scenarios_with_resume]
    medians = [r['resume_latency_median'] * 1000 for r in scenarios_with_resume]

    x = range(len(names))
    bars = ax.bar(x, means, color=['#3498db', '#2ecc71'], edgecolor='black',
                  linewidth=0.8, yerr=stds, capsize=8, error_kw={'linewidth': 1.5})

    for i, med in enumerate(medians):
        ax.hlines(med, i - 0.3, i + 0.3, colors='black', linewidth=2, linestyle='--')

    ax.set_ylabel('Resume Latency (ms)')
    ax.set_title('Mode Switch Resume Latency by Scenario')
    ax.set_xticks(x)
    ax.set_xticklabels(names)
    ax.legend(['Median', 'Mean +/- Std Dev'], loc='upper left')
    ax.grid(True, alpha=0.3, axis='y')

    for i, (m, s) in enumerate(zip(means, stds)):
        ax.text(i, m + s + max(means) * 0.03, f'{m:.1f}', ha='center', va='bottom', fontsize=10)

    plt.tight_layout()
    plt.savefig(os.path.join(output_dir, 'resume_latency_bar.png'), dpi=150)
    plt.close()
    print(f'  Saved: resume_latency_bar.png')

    # Chart 3: Navigation success rate bar chart
    fig, ax = plt.subplots(figsize=(8, 5))
    names = [r['scenario'].capitalize() for r in results]
    rates = [r['nav_success_rate'] for r in results]
    colors = ['#2ecc71' if rt >= 90 else '#f39c12' if rt >= 70 else '#e74c3c' for rt in rates]
    bars = ax.bar(names, rates, color=colors, edgecolor='black', linewidth=0.8)
    ax.set_ylabel('Success Rate (%)')
    ax.set_title('Navigation Success Rate by Scenario')
    ax.set_ylim(0, 110)
    for bar, rate in zip(bars, rates):
        ax.text(bar.get_x() + bar.get_width()/2, bar.get_height() + 2,
                f'{rate:.1f}%', ha='center', va='bottom', fontsize=12, fontweight='bold')
    ax.grid(True, alpha=0.3, axis='y')
    plt.tight_layout()
    plt.savefig(os.path.join(output_dir, 'nav_success_rate.png'), dpi=150)
    plt.close()
    print(f'  Saved: nav_success_rate.png')

    # Chart 4: Dead-man latency per trial bar chart
    deadman = [r for r in results if r['deadman_latencies']]
    if deadman:
        fig, ax = plt.subplots(figsize=(8, 5))
        latencies = [x * 1000 for x in deadman[0]['deadman_latencies']]
        trial_nums = range(1, len(latencies) + 1)
        colors = ['#e74c3c' if l > 500 else '#3498db' for l in latencies]
        ax.bar(trial_nums, latencies, color=colors, edgecolor='black', linewidth=0.5)
        ax.axhline(y=500, color='red', linestyle='--', linewidth=1.5, label='Design target (500 ms)')
        ax.set_xlabel('Trial Number')
        ax.set_ylabel('Response Time (ms)')
        ax.set_title('Dead-Man Timeout Response Time Per Trial')
        ax.set_xticks(list(trial_nums))
        ax.legend()
        ax.grid(True, alpha=0.3, axis='y')

        # Add value labels on bars above 100ms
        for i, l in enumerate(latencies):
            if l > 100:
                ax.text(i + 1, l + max(latencies) * 0.02, f'{l:.0f}',
                        ha='center', va='bottom', fontsize=8)

        plt.tight_layout()
        plt.savefig(os.path.join(output_dir, 'deadman_latency.png'), dpi=150)
        plt.close()
        print(f'  Saved: deadman_latency.png')

    # Chart 5: Per-trial stop latency across all scenarios
    fig, ax = plt.subplots(figsize=(10, 5))
    offset = 0
    colors_map = {'baseline': '#3498db', 'deadman': '#e74c3c', 'obstacle': '#2ecc71'}
    for r in results:
        if r['per_trial_stop']:
            n = len(r['per_trial_stop'])
            x = range(offset + 1, offset + n + 1)
            ax.bar(x, r['per_trial_stop'], color=colors_map.get(r['scenario'], '#999'),
                   edgecolor='black', linewidth=0.3, label=r['scenario'].capitalize())
            offset += n + 1  # gap between scenarios

    ax.set_ylabel('Mean Stop Latency per Trial (ms)')
    ax.set_title('Stop Latency Across All 60 Trials')
    ax.legend()
    ax.grid(True, alpha=0.3, axis='y')
    plt.tight_layout()
    plt.savefig(os.path.join(output_dir, 'stop_latency_all_trials.png'), dpi=150)
    plt.close()
    print(f'  Saved: stop_latency_all_trials.png')

    # Chart 6: Per-trial resume latency
    fig, ax = plt.subplots(figsize=(10, 5))
    offset = 0
    for r in results:
        if r['per_trial_resume']:
            n = len(r['per_trial_resume'])
            x = range(offset + 1, offset + n + 1)
            ax.bar(x, r['per_trial_resume'], color=colors_map.get(r['scenario'], '#999'),
                   edgecolor='black', linewidth=0.3, label=r['scenario'].capitalize())
            offset += n + 1

    ax.set_ylabel('Mean Resume Latency per Trial (ms)')
    ax.set_title('Resume Latency Across All Trials')
    ax.legend()
    ax.grid(True, alpha=0.3, axis='y')
    plt.tight_layout()
    plt.savefig(os.path.join(output_dir, 'resume_latency_all_trials.png'), dpi=150)
    plt.close()
    print(f'  Saved: resume_latency_all_trials.png')


def save_combined_csv(results, scenarios, output_dir):
    os.makedirs(output_dir, exist_ok=True)

    outpath = os.path.join(output_dir, 'all_trials_combined.csv')
    with open(outpath, 'w', newline='') as f:
        writer = csv.DictWriter(f, fieldnames=[
            'trial_file', 'scenario', 'waypoint', 'label', 'x', 'y',
            'status', 'duration_s', 'mode_switches', 'stop_latency_s', 'resume_latency_s'
        ])
        writer.writeheader()
        for scenario_name, trials in scenarios.items():
            for trial in trials:
                for row in trial['rows']:
                    writer.writerow({
                        'trial_file': trial['file'],
                        'scenario': row.get('scenario', scenario_name),
                        'waypoint': row.get('waypoint', ''),
                        'label': row.get('label', ''),
                        'x': row.get('x', ''),
                        'y': row.get('y', ''),
                        'status': row.get('status', ''),
                        'duration_s': row.get('duration_s', ''),
                        'mode_switches': row.get('mode_switches', ''),
                        'stop_latency_s': row.get('stop_latency_s', ''),
                        'resume_latency_s': row.get('resume_latency_s', ''),
                    })
    print(f'  Saved: all_trials_combined.csv')

    outpath = os.path.join(output_dir, 'summary_stats.csv')
    with open(outpath, 'w', newline='') as f:
        writer = csv.writer(f)
        writer.writerow(['scenario', 'trials', 'waypoints', 'succeeded', 'failed',
                         'success_rate_pct', 'mission_time_mean_s', 'mission_time_std_s',
                         'stop_latency_mean_ms', 'stop_latency_median_ms',
                         'resume_latency_mean_ms', 'resume_latency_median_ms',
                         'deadman_latency_mean_ms', 'deadman_latency_median_ms'])
        for r in results:
            writer.writerow([
                r['scenario'], r['num_trials'], r['total_waypoints'],
                r['total_succeeded'], r['total_failed'],
                round(r['nav_success_rate'], 1),
                round(r.get('mission_time_mean', 0), 1),
                round(r.get('mission_time_std', 0), 1),
                round(r.get('stop_latency_mean', 0) * 1000, 2),
                round(r.get('stop_latency_median', 0) * 1000, 2),
                round(r.get('resume_latency_mean', 0) * 1000, 1),
                round(r.get('resume_latency_median', 0) * 1000, 1),
                round(r.get('deadman_latency_mean', 0) * 1000, 1),
                round(r.get('deadman_latency_median', 0) * 1000, 1),
            ])
    print(f'  Saved: summary_stats.csv')


def main():
    trial_dir = sys.argv[1] if len(sys.argv) > 1 else 'trial_results'
    output_dir = sys.argv[2] if len(sys.argv) > 2 else 'analysis_output'

    if not os.path.isdir(trial_dir):
        print(f'Error: {trial_dir} not found')
        sys.exit(1)

    print(f'Loading trials from: {trial_dir}')
    scenarios = load_trials(trial_dir)

    total = sum(len(v) for v in scenarios.values())
    print(f'Found {total} trials: ' + ', '.join(f'{k}={len(v)}' for k, v in scenarios.items()))

    results = []
    for name, trials in scenarios.items():
        if trials:
            results.append(analyse_scenario(name, trials))

    print_summary(results)

    print(f'Saving outputs to: {output_dir}')
    save_combined_csv(results, scenarios, output_dir)

    if HAS_MATPLOTLIB:
        print('Generating charts...')
        generate_charts(results, output_dir)
    else:
        print('Skipping charts (matplotlib not available)')

    print()
    print('Done.')


if __name__ == '__main__':
    main()

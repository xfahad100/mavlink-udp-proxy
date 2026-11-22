#!/usr/bin/env python3
"""Read local proxy evidence offline. Does not open UART, IPC or any network."""
import argparse
from collections import Counter
import json
from pathlib import Path


def analyze(paths):
    starts, exits, statuses, skipped = 0, Counter(), [], 0
    session = 0
    for path in paths:
        for line in Path(path).read_text(errors='replace').splitlines():
            try:
                row = json.loads(line)
                if not isinstance(row, dict): raise ValueError('not an object')
            except (ValueError, TypeError):
                skipped += 1
                continue
            if row.get('event') == 'start':
                starts += 1
                session += 1
            elif row.get('event') == 'exit':
                exits[row.get('reason', 'unknown')] += 1
            elif row.get('event') == 'status':
                row['_session'] = session
                statuses.append(row)
    outages, current = [], None
    for row in statuses:
        stopped = row.get('armed') == 1 and row.get('rc') == 1 and row.get('tx_hz', 0) == 0
        if not stopped:
            current = None
            continue
        if current is None or current['session'] != row['_session']:
            current = dict(session=row['_session'], first_fc_boot_s=row.get('fc_boot_s', -1),
                           last_fc_boot_s=row.get('fc_boot_s', -1), status_records=0,
                           first_rejection=row.get('first_rejection') or row.get('reason'),
                           alignment_loss=row.get('last_alignment_loss'),
                           vins_generation=row.get('vins_generation'), vins_resets=row.get('vins_resets'))
            outages.append(current)
        current.update(last_fc_boot_s=row.get('fc_boot_s', -1), rx_hz=row.get('rx_hz'),
                       last_reason=row.get('reason'), vins_state=row.get('vins_state'),
                       vins_faults=row.get('vins_faults'), reject_counts=row.get('reject_counts'))
        current['status_records'] += 1
    return dict(process_starts=starts, exit_reasons=dict(exits), status_records=len(statuses),
                malformed_lines=skipped, armed_source2_zero_tx_intervals=outages,
                limitations='One-second proxy snapshots. TX counts queued MAVLink messages, not Pixhawk acknowledgements. Missing files/records cannot establish flight continuity.')


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('logs', nargs='+', help='JSONL files, oldest first (.1 before the active file)')
    parser.add_argument('--json', action='store_true', help='machine-readable report')
    args = parser.parse_args()
    try:
        report = analyze(args.logs)
    except OSError as error:
        parser.exit(1, str(error)+'\n')
    if args.json:
        print(json.dumps(report, indent=2))
        return
    print(f"Process starts: {report['process_starts']}; status records: {report['status_records']}; malformed/truncated lines: {report['malformed_lines']}")
    for reason, count in report['exit_reasons'].items():
        print(f'Exits ({count}): {reason}')
    for outage in report['armed_source2_zero_tx_intervals']:
        print(f"Armed Source 2 / zero TX: FC uptime {outage['first_fc_boot_s']}–{outage['last_fc_boot_s']} s; RX {outage['rx_hz']} Hz")
        print(f"  First rejection: {outage['first_rejection']}; alignment loss: {outage['alignment_loss']}")
        print(f"  VINS generation/reset: {outage['vins_generation']}/{outage['vins_resets']}; latest state/faults: {outage['vins_state']}/{outage['vins_faults']}")
    print(report['limitations'])


if __name__ == '__main__':
    main()

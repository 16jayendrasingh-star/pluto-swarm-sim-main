"""Check the five-profile ROS campaign against its commands, reports and metrics."""
import argparse
import csv
import json
import math
from pathlib import Path

EXPECTED = {('inner-thrust','hybrid-warmup'), ('inner-thrust','kalman'),
            ('none','hybrid-warmup'), ('none','kalman'), ('full','hybrid-warmup')}


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('results',type=Path)
    args = parser.parse_args()
    with (args.results/'results.csv').open() as stream:
        rows = list(csv.DictReader(stream))
    assert len(rows) == 5
    assert {(row['dob'],row['filter']) for row in rows} == EXPECTED
    common = None
    completed = []
    for row in rows:
        folder = Path(row['output'])
        result = json.loads((folder/'result.json').read_text())
        report = json.loads((folder/'mission_v4_n6_report.json').read_text())
        metrics = json.loads((folder/'aligned_metrics.json').read_text())
        command = json.loads((folder/'command.json').read_text())
        parameters = dict(item.split(':=',1) for item in command if ':=' in item)
        assert parameters['physics_engine'] == 'pybullet'
        assert parameters['controller_profile'] == 'baseline_pid'
        assert parameters['dob_mode'] == row['dob']
        assert parameters['filter_type'] == row['filter']
        comparable = {k:v for k,v in parameters.items() if k not in ('dob_mode','filter_type','log_dir')}
        if common is None:
            common = comparable
        assert common == comparable
        assert row['outcome'] == result['outcome'] == report['outcome']
        for field, key in [('tracking_rms_cm','wave_tracking_rms_cm'),('visual_rms_cm','wave_estimate_rms_cm')]:
            assert math.isclose(float(row[field]),result[field])
            assert math.isclose(result[field],metrics[key])
        assert (folder/'console.log').is_file() and (folder/'timeseries.csv').is_file()
        assert row['evaluation_status'] == result['evaluation_status']
        if result['evaluation_status'] == 'HARD_LANDING':
            assert report['plant']['hard_landings']
            assert not row['rank']
        if result['evaluation_status'] == 'PASS':
            assert result['outcome'] == 'COMPLETED'
            assert result['wave_tracking_samples'] >= 6000
            assert result['wave_visual_samples'] >= 6000
            assert result['minimum_separation_m'] >= .35
            assert not report['plant']['hard_landings']
            events = report['events']
            kinds = [event[1] for event in events]
            for required in ('ARM_AFTER_PREFLIGHT','WAVE_STARTED','WAVE_STOP_REQUESTED','LANDING_STARTED','MISSION_END'):
                assert required in kinds
            begin = next(event[0] for event in events if event[1]=='WAVE_STARTED')
            stop = next(event[0] for event in events if event[1]=='WAVE_STOP_REQUESTED')
            assert stop-begin >= 19.99
            completed.append(row)
    ordering = [(float(row['tracking_rms_cm']),float(row['visual_rms_cm'])) for row in completed]
    assert ordering == sorted(ordering)
    assert [int(row['rank']) for row in completed] == list(range(1,len(completed)+1))
    verification = dict(configurations=5, completed_without_landing_or_separation_failure=len(completed),
                        failures=[dict(profile=row['profile'],status=row['evaluation_status']) for row in rows if row['evaluation_status']!='PASS'],
                        common_parameters=common, scoring='time-aligned truth over planner WAVE phase',
                        camera_hidden_test='see anti_leak/mission_v4_n6_report.json',
                        ranked_profiles=[dict(rank=int(row['rank']),dob=row['dob'],filter=row['filter']) for row in completed])
    (args.results/'verification.json').write_text(json.dumps(verification,indent=2)+'\n')
    print(json.dumps(verification,indent=2))


if __name__ == '__main__':
    main()

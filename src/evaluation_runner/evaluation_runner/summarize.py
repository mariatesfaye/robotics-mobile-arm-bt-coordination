import argparse
import csv
import json

from evaluation_runner.protocol import summarize


def main(args=None) -> None:
    parser = argparse.ArgumentParser()
    parser.add_argument('trials', nargs='?', default='eval_results/trials.csv')
    parsed = parser.parse_args(args=args)
    with open(parsed.trials, newline='', encoding='utf-8') as f:
        rows = list(csv.DictReader(f))
    print(json.dumps(summarize(rows), indent=2, default=str))

import argparse
import json
from pathlib import Path
from .pipeline import run_pipeline


def main():
    parser = argparse.ArgumentParser(description="Smart parcel robot system-identification and simulation-twin pipeline")
    parser.add_argument("--root", default=".", help="Project root")
    parser.add_argument("--input", default=None, help="Optional measured CSV with time_s,input_v,speed_rad_s")
    args = parser.parse_args()
    summary = run_pipeline(Path(args.root), args.input)
    print(json.dumps(summary, indent=2))

if __name__ == "__main__":
    main()

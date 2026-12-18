import argparse
import secrets
import sys

parser = argparse.ArgumentParser()
parser.add_argument("--seed", type=int, default=secrets.randbelow(10**9))
parser.add_argument("--verify", action="store_true")
args, extra = parser.parse_known_args()
sys.argv[1:] = extra
from isaacsim import SimulationApp
app = SimulationApp({"headless": True})
try:
    from scene import build, PATH
    build(args.seed)
    print("BUILT", PATH, args.seed, flush=True)
    if args.verify:
        from verify import run
        run()
except Exception:
    import traceback
    traceback.print_exc()
    app.close(exit_code=1)
    raise
else:
    app.close()

"""Formal product-controller checks using original abstraction, symbolic and vectorized code.

Usage from repository root:
  python examples/formal_validation.py --profile toy
  python examples/formal_validation.py --profile demo
  python examples/formal_validation.py --profile fine
  python examples/formal_validation.py --profile paper --allow-large

The paper profile allocates a potentially large graph; it is OFF unless explicitly
requested. A PASS is a finite-symbolic-controller certificate, not a proof that
abstraction's floating-point enclosures cover every continuous trajectory.
"""
import argparse
import json
import sys
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT))
sys.path.insert(0, str(ROOT / 'src'))

from examples import mission_controller as vectorized
from examples.transition_examples import make_robot, robot_successors, load_toy_model
from symbolic_control import ControlGrid, GridConfig, RealModel, UniformStateGrid, demo_config
from symbolic_control.mission.robust_validation import validate_robust_controller, check_successors
from symbolic_control.mission.product_system import build_transition_csr


def main():
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument('--profile', choices=['toy','demo','fine','paper'], default='toy')
    ap.add_argument('--allow-large', action='store_true', help='explicitly permit full paper grid')
    ap.add_argument('--transition-source', choices=['vectorized','symbolic'], default='vectorized',
                    help="full symbolic g via CSR (slower) or vectorized's equivalent construction")
    args = ap.parse_args()

    if args.profile == 'toy':
        fixture = load_toy_model()
        aut = vectorized.automate_exemple()
        offsets, targets = vectorized.toy_to_csr(fixture)
        ctrl = vectorized.synthesize(offsets, targets, vectorized.toy_labels(fixture), aut,
                              len(fixture['states']), len(fixture['controls']), verbose=False)
        report = validate_robust_controller(ctrl, offsets, targets)
    else:
        if args.profile == 'paper' and not args.allow_large:
            ap.error('Paper mode builds up to 4,500,015 state-control pairs. Add --allow-large only after checking RAM.')
        if args.profile == 'fine':
            cfg, _ = demo_config()
            fine_cfg = GridConfig(state_counts=(40,40,24))
            model, grid, controls = RealModel(cfg), UniformStateGrid(cfg, fine_cfg), ControlGrid(cfg, fine_cfg)
        else:
            model, grid, controls = make_robot(args.profile)
        aut = vectorized.automate_exemple()
        print('Building ORIGINAL team transitions (not the waypoint demo)...',flush=True)
        if args.transition_source == 'symbolic':
            print('Building CSR by calling symbolic robot_successors for EVERY pair...',flush=True)
            def g(xi, sigma):
                return robot_successors(xi, sigma, grid=grid,controls=controls,model=model)
            offsets, targets = build_transition_csr(grid.n_states, controls.n_controls, g)
            ctrl = vectorized.synthesize(offsets, targets, vectorized.build_labels(grid),aut,
                                  grid.n_states, controls.n_controls)
        else:
            ctrl, offsets, targets = vectorized.build_robot_controller(grid, controls, model, aut,
                                       progress=max(1,grid.n_states//8))
        print('Checking formal rank/fixed-point properties...',flush=True)
        report = validate_robust_controller(ctrl, offsets, targets)
        states = [(0,0), (1,0), (grid.q((4.5,9,0.0)), 7),
                  (grid.q((2.625,1.625,-1.67)), 7)]
        report['symbolic_on_demand_transition_checks'] = check_successors(
            offsets, targets, states, robot_successors=robot_successors,
            grid=grid,controls=controls,model=model)
    print(json.dumps(report, indent=2))
    if report['initial_winning'] == 0:
        print('RESULT: No robust winning initial state certified on this profile.')
        print('Do not replace the robust controller with a successful waypoint simulation.')
    else:
        print('RESULT: Nonempty robust winning initial set on this finite abstraction.')


if __name__ == '__main__':
    main()

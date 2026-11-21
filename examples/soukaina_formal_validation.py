"""Formal product-controller checks using original Group 1, Group 2 and Aya code.

Usage from repository root:
  python examples/soukaina_formal_validation.py --profile toy
  python examples/soukaina_formal_validation.py --profile demo
  python examples/soukaina_formal_validation.py --profile fine
  python examples/soukaina_formal_validation.py --profile paper --allow-large

The paper profile allocates a potentially large graph; it is OFF unless explicitly
requested. A PASS is a finite-symbolic-controller certificate, not a proof that
Group 1's floating-point enclosures cover every continuous trajectory.
"""
import argparse
import json
import sys
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT))
sys.path.insert(0, str(ROOT / 'src'))

from examples import draft2 as aya
from examples.group2_starter import make_robot, robot_successors, load_toy_model
from symbolic_control import ControlGrid, GridConfig, RealModel, UniformStateGrid, demo_config
from symbolic_control.mission.robust_validation import validate_robust_controller, check_group2_successors
from symbolic_control.mission.product_system import csr_from_group2


def main():
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument('--profile', choices=['toy','demo','fine','paper'], default='toy')
    ap.add_argument('--allow-large', action='store_true', help='explicitly permit full paper grid')
    ap.add_argument('--transition-source', choices=['aya','group2'], default='aya',
                    help="full Group 2 g via CSR (slower) or Aya's equivalent construction")
    args = ap.parse_args()

    if args.profile == 'toy':
        fixture = load_toy_model()
        aut = aya.automate_exemple()
        offsets, targets = aya.toy_to_csr(fixture)
        ctrl = aya.synthesize(offsets, targets, aya.toy_labels(fixture), aut,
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
        aut = aya.automate_exemple()
        print('Building ORIGINAL team transitions (not the waypoint demo)...',flush=True)
        if args.transition_source == 'group2':
            print('Building CSR by calling Group 2 robot_successors for EVERY pair...',flush=True)
            def g(xi, sigma):
                return robot_successors(xi, sigma, grid=grid,controls=controls,model=model)
            offsets, targets = csr_from_group2(grid.n_states, controls.n_controls, g)
            ctrl = aya.synthesize(offsets, targets, aya.build_labels(grid),aut,
                                  grid.n_states, controls.n_controls)
        else:
            ctrl, offsets, targets = aya.build_robot_controller(grid, controls, model, aut,
                                       progress=max(1,grid.n_states//8))
        print('Checking formal rank/fixed-point properties...',flush=True)
        report = validate_robust_controller(ctrl, offsets, targets)
        states = [(0,0), (1,0), (grid.q((4.5,9,0.0)), 7),
                  (grid.q((2.625,1.625,-1.67)), 7)]
        report['group2_on_demand_transition_checks'] = check_group2_successors(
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

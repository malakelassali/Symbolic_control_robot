"""Independent checks of vectorized's result and symbolic's reachability semantics."""
import unittest
import numpy as np

from tests._support import ROOT
from examples.transition_examples import load_toy_model
from examples import mission_controller as vectorized
from symbolic_control.mission import synthesize_product, choose_verified_control, build_transition_csr
from symbolic_control.mission.robust_validation import validate_robust_controller


class RobustValidationTests(unittest.TestCase):
    def setUp(self):
        self.fx = load_toy_model()
        self.aut = vectorized.automate_exemple()
        self.offsets, self.targets = vectorized.toy_to_csr(self.fx)
        self.ctrl = vectorized.synthesize(
            self.offsets,self.targets,vectorized.toy_labels(self.fx),self.aut,
            len(self.fx['states']),len(self.fx['controls']),verbose=False)

    def test_full_finite_product_certificate(self):
        report = validate_robust_controller(self.ctrl,self.offsets,self.targets,chunk_states=2)
        self.assertEqual(report['fixed_point_and_rank_checks'],'PASS')
        self.assertEqual(report['initial_winning'],3)

    def test_detect_incorrect_allowed_control(self):
        # Wrong action 1 from toy state 1 violates robustness.
        self.ctrl.allowed[0,1,1] = True
        with self.assertRaisesRegex(AssertionError, 'Non-progressing allowed control'):
            validate_robust_controller(self.ctrl,self.offsets,self.targets,chunk_states=2)

    def test_build_transition_csr_matches_vectorized_exactly(self):
        from examples.transition_examples import toy_successors
        o,t = build_transition_csr(len(self.fx['states']),len(self.fx['controls']),
                              lambda xi,sigma:toy_successors(xi,sigma,self.fx))
        self.assertTrue(np.array_equal(o,self.offsets))
        self.assertTrue(np.array_equal(t,self.targets))

    def test_verified_command_uses_actual_symbolic_successors(self):
        from examples.transition_examples import toy_successors
        g = lambda xi,sigma:toy_successors(xi,sigma,self.fx)
        self.assertEqual(choose_verified_control(self.ctrl, self.ctrl.initial_memory(1), 1, g), 0)
        self.assertIsNone(choose_verified_control(self.ctrl, 3, 6, g))
        self.ctrl.allowed[0, 1, 1] = True
        self.ctrl.allowed[0, 1, 0] = False
        with self.assertRaisesRegex(AssertionError, 'Non-progressing successor'):
            choose_verified_control(self.ctrl, 0, 1, g)

    def test_symbolic_independent_solver_agrees_with_vectorized(self):
        from examples.transition_examples import toy_successors
        domain, h2, Xi0, rank = synthesize_product(
            self.fx['states'], self.fx['controls'], self.aut,
            lambda xi,sigma:toy_successors(xi,sigma,self.fx),
            lambda xi:self.fx['labels'][str(xi)])
        self.assertEqual(Xi0,set(self.ctrl.Xi0.tolist()))
        self.assertEqual(len(domain),int(np.count_nonzero(self.ctrl.rank>=0)))
        for xi in self.fx['states']:
            for psi in self.aut.Q:
                if psi not in self.aut.F:
                    self.assertEqual(h2.get((psi,xi),[]),self.ctrl.h2[(psi,xi)])

if __name__=='__main__':unittest.main()

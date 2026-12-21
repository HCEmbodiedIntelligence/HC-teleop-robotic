import unittest

from adapters.core.solver_rearm import SolverRearmGate


class SolverRearmGateTests(unittest.TestCase):
    def test_full_home_rearm_sequence_rejects_stale_solver_output(self):
        gate = SolverRearmGate()

        gate.start_homing()
        self.assertTrue(gate.blocked)
        self.assertFalse(gate.observe_solver_output(100))

        gate.homing_complete()
        self.assertTrue(gate.observe_feedback())
        gate.reset_published(200)

        self.assertFalse(gate.observe_solver_output(201))
        self.assertFalse(gate.observe_reset_ack(200))
        self.assertTrue(gate.observe_reset_ack(210))
        self.assertFalse(gate.observe_solver_output(199))
        self.assertFalse(gate.observe_solver_output(210))
        self.assertTrue(gate.observe_solver_output(211))
        self.assertEqual(gate.state, SolverRearmGate.WAIT_RELEASE)

        self.assertFalse(gate.observe_clutch(True))
        self.assertTrue(gate.blocked)
        self.assertFalse(gate.observe_clutch(False))
        self.assertEqual(gate.state, SolverRearmGate.WAIT_PRESS)
        self.assertTrue(gate.observe_clutch(True))
        self.assertFalse(gate.blocked)

    def test_release_during_reset_is_remembered_but_cannot_rearm_early(self):
        gate = SolverRearmGate()
        gate.start_homing()
        gate.homing_complete()

        self.assertFalse(gate.observe_clutch(False))
        self.assertTrue(gate.observe_feedback())
        gate.reset_published(10)
        self.assertFalse(gate.observe_clutch(False))
        self.assertTrue(gate.observe_reset_ack(11))
        self.assertTrue(gate.observe_solver_output(12))
        self.assertEqual(gate.state, SolverRearmGate.WAIT_PRESS)
        self.assertTrue(gate.observe_clutch(True))

    def test_grip_held_through_reset_still_requires_release_then_press(self):
        gate = SolverRearmGate()
        gate.start_homing()
        gate.homing_complete()
        gate.observe_feedback()
        gate.reset_published(10)
        gate.observe_clutch(True)
        gate.observe_reset_ack(11)
        gate.observe_solver_output(12)
        self.assertEqual(gate.state, SolverRearmGate.WAIT_RELEASE)
        self.assertFalse(gate.observe_clutch(True))
        self.assertFalse(gate.observe_clutch(False))
        self.assertEqual(gate.state, SolverRearmGate.WAIT_PRESS)
        self.assertTrue(gate.observe_clutch(True))

    def test_reset_requires_positive_timestamp_and_correct_phase(self):
        gate = SolverRearmGate()
        with self.assertRaises(RuntimeError):
            gate.reset_published(1)

        gate.start_homing()
        gate.homing_complete()
        gate.observe_feedback()
        with self.assertRaises(ValueError):
            gate.reset_published(0)


if __name__ == "__main__":
    unittest.main()


def test_clutch_resume_restarts_reset_from_any_phase_and_keeps_release():
    from adapters.core.solver_rearm import SolverRearmGate

    gate = SolverRearmGate()
    gate.start_homing()
    gate.observe_clutch(False)  # grips released for the home gesture
    gate.homing_complete()
    assert gate.observe_feedback()
    gate.reset_published(10)
    # First Grip press arrives while the post-home reset ACK is still pending.
    gate.restart_for_clutch_resume()
    gate.homing_complete()
    assert gate.observe_feedback()
    gate.reset_published(20)
    assert gate.observe_reset_ack(30)
    assert gate.observe_solver_output(40)
    # Release was already observed, so the held press opens control directly.
    assert gate.state == gate.WAIT_PRESS
    assert gate.observe_clutch(True)
    assert not gate.blocked

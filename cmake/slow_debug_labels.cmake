# Label `slow_debug`: tests that take longer than 5 min in the gcc-11 Debug CI job
# (list from main 5aba1d5e, build run 53079039154 attempt 3). Only the pull-request
# Debug jobs skip them; Release jobs, main pushes and release verification run the
# full suite. Test code, verdicts and tolerances are unchanged.
# One test name per indented line: the CI step counts these lines and requires the
# same number of labelled tests, so a renamed test cannot drop out silently.
set_tests_properties(
  L5DaePitch.P10c_SportsJackingMagnitude
  L5DaePitch.P10b_SportsReactionPair
  ToeGeometry52b.G1G2_L3L4StandstillRackSweep
  L5DaePitch.P10_SportsSkidpadRollBudget
  L5DaePitch.P10c_AntidiveJackingMagnitude
  L5DaePitch.P10b_AntidiveReactionPair
  L5DaePitch.P1_Sports35
  L5DaePitch.K3_RelaxedSports35
  L5DaePitch.P1_Sports25
  L5DaePitch.K3_RelaxedSports25
  L5DaePitch.P2prime_Sports10NotWorse
  PROPERTIES LABELS slow_debug)

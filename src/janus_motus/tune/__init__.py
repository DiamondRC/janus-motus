"""
Bayesian-optimisation tuning of SERVO_PID1's gains (janus-motus tune).

space: the gains searched and their bounds. loop: the PID's linear loop on
the stage model (peak sensitivity). objective: the selectable score
(tracking, tripping or a blend) over a session plan's references, simulated
on the stage model. optimiser: TuRBO-1 (needs the 'tune' extra).
"""

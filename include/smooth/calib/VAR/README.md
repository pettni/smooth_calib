WHY DO THIS?

 - Define relative sensor frames with ease
 - Non-time dependent calibration problems
 - Time-varying biases
 - Remove math from residuals

Need a tree-like structure to represent how residuals depend on other expressions.

 - Base value + time derivatives
 - Propagate values and derivatives
 - Only evaluate what's needed

WHY IS THIS DIFFICULT

 - there are a lot of derivatives (multiple dependent vars, different orders)
 - storing values: some are constant

CHOICES
 - how to deal with time?
   [ ] time is an Expr<double>. This would be more elegant, but we need different time vars for every residual. Doesn't work with tree structure.
   [X] SAME time is an argument. Need to add interface for time derivatives.
 - how to represent tree branches?
   [ ] report (ptr, order) via virtual function
   [ ] tree traversal (how to encode order?)
   [x] no reporting, vars are part of derivative output
 - how to handle time derivatives?
   [ ] as a separate expression
   [x] SAME: use time
   [ ] Bundle<>
 - how to compute values?
   [ ] bottom-up tree traversal: no re-computation, but problem since we don't know the time
   [x] SAME recursive: simpler (can pass t), but will re-compute nodes that feed to different leaves.
 - where to store values and derivatives?
   [ ] in the expression. Good since there is less state, but requires re-calculation. Also bad since we don't know how many derivatives that are required.
   [ ] externally in "VariableManager". Can be more dynamic (only the necessary ones).
   [ ] both, update at each iteration [Ceres]
   [x] SAME do not store them, use recursive computation. Can add memoization later.
 - how to represent derivatives?
   [X] forward diff -- w.r.t. atomics. This is the needed end result.
   [ ] backward diff -- w.r.t. residuals.
   [ ] myopic -- just for the expr. Inefficient since they need to be multipled eventually.

DIFFERENCES FROM KINEMATIC_VAR:
  NO REPORTING
  FORWARD DIFF



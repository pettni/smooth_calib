DESIGN

* Forward derivatives w.r.t. atomics, held externally in map.
* Expr<X> and Traj<X>. Traj<X> returns Expr<X> when provided a Expr<double>.
* Expr contain shared ptrs to dependencies.
* Traj contain shared ptrs to dependencies.

DFS search:
  For each node:
    Recursive visit all static dependencies
    Determine dynamic dependencies
    Recursive visit all dynamic dependencies
    update() self
    Mark self as visitied (store pointer to current residual address)

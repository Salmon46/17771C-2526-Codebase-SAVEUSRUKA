#pragma once

// ============================================================================
// MPC STACK & HORIZON SELECTOR
// Change these values to switch the MPC backend and prediction horizon.
// Stacks: 3 (ltv_rich), 4 (nmpc_rich), 6 (nmpc_full)
// Horizons: 20, 40, 60
// ============================================================================
#define ACTIVE_MPC_STACK 10
#define ACTIVE_MPC_HORIZON 20

// Trajectory runner debug toggle:
// 0 = use safe fallback tracker
// 1 = use generated MPC solver in mpcTrajectoryTask
#define USE_TRAJ_MPC 1

// Trajectory debugging / hardening toggles.
// Keep these off while isolating faults, then enable one at a time.
// 0 = disabled
// 1 = enabled
#define MPC_STRICT_TRAJECTORY_CSV_VALIDATION 1
#define MPC_STRICT_TRAJECTORY_SEMANTIC_VALIDATION 0

// Extra solver guards:
// 0 = disabled
// 1 = halt if parameter pack size is wrong
#define MPC_ENFORCE_PACK_COUNT 1

// --- Abstraction Layer ---
#if ACTIVE_MPC_STACK == 3
  #if ACTIVE_MPC_HORIZON == 20
    extern "C" {
      #include "control/solvers/stack3_ltv_rich_n20_bindings.h"
    }
    using MpcCache = stack3_ltv_rich_N20Cache;
    #define MPC_SOLVER_LABEL "stack3_ltv_rich_n20"
    #define mpc_new stack3_ltv_rich_n20_new
    #define mpc_solve stack3_ltv_rich_n20_solve
    #define mpc_free stack3_ltv_rich_n20_free
    #define MPC_NUM_DECISION_VARIABLES STACK3_LTV_RICH_N20_NUM_DECISION_VARIABLES
    #define MPC_NUM_PARAMETERS STACK3_LTV_RICH_N20_NUM_PARAMETERS
    #define MPC_EXIT_STATUS stack3_ltv_rich_N20ExitStatus
    #define isFatalSolverError(s) ((s) == MPC_EXIT_STATUS::stack3_ltv_rich_N20NotConvergedCost || \
                                   (s) == MPC_EXIT_STATUS::stack3_ltv_rich_N20NotConvergedNotFiniteComputation)
  #elif ACTIVE_MPC_HORIZON == 40
    extern "C" {
      #include "control/solvers/stack3_ltv_rich_n40_bindings.h"
    }
    using MpcCache = stack3_ltv_rich_N40Cache;
    #define MPC_SOLVER_LABEL "stack3_ltv_rich_n40"
    #define mpc_new stack3_ltv_rich_n40_new
    #define mpc_solve stack3_ltv_rich_n40_solve
    #define mpc_free stack3_ltv_rich_n40_free
    #define MPC_NUM_DECISION_VARIABLES STACK3_LTV_RICH_N40_NUM_DECISION_VARIABLES
    #define MPC_NUM_PARAMETERS STACK3_LTV_RICH_N40_NUM_PARAMETERS
    #define MPC_EXIT_STATUS stack3_ltv_rich_N40ExitStatus
    #define isFatalSolverError(s) ((s) == MPC_EXIT_STATUS::stack3_ltv_rich_N40NotConvergedCost || \
                                   (s) == MPC_EXIT_STATUS::stack3_ltv_rich_N40NotConvergedNotFiniteComputation)
  #elif ACTIVE_MPC_HORIZON == 60
    extern "C" {
      #include "control/solvers/stack3_ltv_rich_n60_bindings.h"
    }
    using MpcCache = stack3_ltv_rich_N60Cache;
    #define MPC_SOLVER_LABEL "stack3_ltv_rich_n60"
    #define mpc_new stack3_ltv_rich_n60_new
    #define mpc_solve stack3_ltv_rich_n60_solve
    #define mpc_free stack3_ltv_rich_n60_free
    #define MPC_NUM_DECISION_VARIABLES STACK3_LTV_RICH_N60_NUM_DECISION_VARIABLES
    #define MPC_NUM_PARAMETERS STACK3_LTV_RICH_N60_NUM_PARAMETERS
    #define MPC_EXIT_STATUS stack3_ltv_rich_N60ExitStatus
    #define isFatalSolverError(s) ((s) == MPC_EXIT_STATUS::stack3_ltv_rich_N60NotConvergedCost || \
                                   (s) == MPC_EXIT_STATUS::stack3_ltv_rich_N60NotConvergedNotFiniteComputation)
  #endif

#elif ACTIVE_MPC_STACK == 4
  #if ACTIVE_MPC_HORIZON == 20
    extern "C" {
      #include "control/solvers/stack4_nmpc_rich_n20_bindings.h"
    }
    using MpcCache = stack4_nmpc_rich_N20Cache;
    #define MPC_SOLVER_LABEL "stack4_nmpc_rich_n20"
    #define mpc_new stack4_nmpc_rich_n20_new
    #define mpc_solve stack4_nmpc_rich_n20_solve
    #define mpc_free stack4_nmpc_rich_n20_free
    #define MPC_NUM_DECISION_VARIABLES STACK4_NMPC_RICH_N20_NUM_DECISION_VARIABLES
    #define MPC_NUM_PARAMETERS STACK4_NMPC_RICH_N20_NUM_PARAMETERS
    #define MPC_EXIT_STATUS stack4_nmpc_rich_N20ExitStatus
    #define isFatalSolverError(s) ((s) == MPC_EXIT_STATUS::stack4_nmpc_rich_N20NotConvergedCost || \
                                   (s) == MPC_EXIT_STATUS::stack4_nmpc_rich_N20NotConvergedNotFiniteComputation)
  #elif ACTIVE_MPC_HORIZON == 40
    extern "C" {
      #include "control/solvers/stack4_nmpc_rich_n40_bindings.h"
    }
    using MpcCache = stack4_nmpc_rich_N40Cache;
    #define MPC_SOLVER_LABEL "stack4_nmpc_rich_n40"
    #define mpc_new stack4_nmpc_rich_n40_new
    #define mpc_solve stack4_nmpc_rich_n40_solve
    #define mpc_free stack4_nmpc_rich_n40_free
    #define MPC_NUM_DECISION_VARIABLES STACK4_NMPC_RICH_N40_NUM_DECISION_VARIABLES
    #define MPC_NUM_PARAMETERS STACK4_NMPC_RICH_N40_NUM_PARAMETERS
    #define MPC_EXIT_STATUS stack4_nmpc_rich_N40ExitStatus
    #define isFatalSolverError(s) ((s) == MPC_EXIT_STATUS::stack4_nmpc_rich_N40NotConvergedCost || \
                                   (s) == MPC_EXIT_STATUS::stack4_nmpc_rich_N40NotConvergedNotFiniteComputation)
  #elif ACTIVE_MPC_HORIZON == 60
    extern "C" {
      #include "control/solvers/stack4_nmpc_rich_n60_bindings.h"
    }
    using MpcCache = stack4_nmpc_rich_N60Cache;
    #define MPC_SOLVER_LABEL "stack4_nmpc_rich_n60"
    #define mpc_new stack4_nmpc_rich_n60_new
    #define mpc_solve stack4_nmpc_rich_n60_solve
    #define mpc_free stack4_nmpc_rich_n60_free
    #define MPC_NUM_DECISION_VARIABLES STACK4_NMPC_RICH_N60_NUM_DECISION_VARIABLES
    #define MPC_NUM_PARAMETERS STACK4_NMPC_RICH_N60_NUM_PARAMETERS
    #define MPC_EXIT_STATUS stack4_nmpc_rich_N60ExitStatus
    #define isFatalSolverError(s) ((s) == MPC_EXIT_STATUS::stack4_nmpc_rich_N60NotConvergedCost || \
                                   (s) == MPC_EXIT_STATUS::stack4_nmpc_rich_N60NotConvergedNotFiniteComputation)
  #endif

#elif ACTIVE_MPC_STACK == 6
  #if ACTIVE_MPC_HORIZON == 20
    extern "C" {
      #include "control/solvers/stack6_nmpc_full_n20_bindings.h"
    }
    using MpcCache = stack6_nmpc_full_N20Cache;
    #define MPC_SOLVER_LABEL "stack6_nmpc_full_n20"
    #define mpc_new stack6_nmpc_full_n20_new
    #define mpc_solve stack6_nmpc_full_n20_solve
    #define mpc_free stack6_nmpc_full_n20_free
    #define MPC_NUM_DECISION_VARIABLES STACK6_NMPC_FULL_N20_NUM_DECISION_VARIABLES
    #define MPC_NUM_PARAMETERS STACK6_NMPC_FULL_N20_NUM_PARAMETERS
    #define MPC_EXIT_STATUS stack6_nmpc_full_N20ExitStatus
    #define isFatalSolverError(s) ((s) == MPC_EXIT_STATUS::stack6_nmpc_full_N20NotConvergedCost || \
                                   (s) == MPC_EXIT_STATUS::stack6_nmpc_full_N20NotConvergedNotFiniteComputation)
  #elif ACTIVE_MPC_HORIZON == 40
    extern "C" {
      #include "control/solvers/stack6_nmpc_full_n40_bindings.h"
    }
    using MpcCache = stack6_nmpc_full_N40Cache;
    #define MPC_SOLVER_LABEL "stack6_nmpc_full_n40"
    #define mpc_new stack6_nmpc_full_n40_new
    #define mpc_solve stack6_nmpc_full_n40_solve
    #define mpc_free stack6_nmpc_full_n40_free
    #define MPC_NUM_DECISION_VARIABLES STACK6_NMPC_FULL_N40_NUM_DECISION_VARIABLES
    #define MPC_NUM_PARAMETERS STACK6_NMPC_FULL_N40_NUM_PARAMETERS
    #define MPC_EXIT_STATUS stack6_nmpc_full_N40ExitStatus
    #define isFatalSolverError(s) ((s) == MPC_EXIT_STATUS::stack6_nmpc_full_N40NotConvergedCost || \
                                   (s) == MPC_EXIT_STATUS::stack6_nmpc_full_N40NotConvergedNotFiniteComputation)
  #elif ACTIVE_MPC_HORIZON == 60
    extern "C" {
      #include "control/solvers/stack6_nmpc_full_n60_bindings.h"
    }
    using MpcCache = stack6_nmpc_full_N60Cache;
    #define MPC_SOLVER_LABEL "stack6_nmpc_full_n60"
    #define mpc_new stack6_nmpc_full_n60_new
    #define mpc_solve stack6_nmpc_full_n60_solve
    #define mpc_free stack6_nmpc_full_n60_free
    #define MPC_NUM_DECISION_VARIABLES STACK6_NMPC_FULL_N60_NUM_DECISION_VARIABLES
    #define MPC_NUM_PARAMETERS STACK6_NMPC_FULL_N60_NUM_PARAMETERS
    #define MPC_EXIT_STATUS stack6_nmpc_full_N60ExitStatus
    #define isFatalSolverError(s) ((s) == MPC_EXIT_STATUS::stack6_nmpc_full_N60NotConvergedCost || \
                                   (s) == MPC_EXIT_STATUS::stack6_nmpc_full_N60NotConvergedNotFiniteComputation)
  #endif

#elif ACTIVE_MPC_STACK == 10
  // ─── Stack 10: Native LTV-Unicycle Controller ──────────────────────────
  // No generated solver needed. The LTV controller runs inline.
  // We still define the horizon so PathTracker/TrajectoryTracker compile.
  // Decision variables and parameters are unused but kept to avoid ifdefs.
  #undef ACTIVE_MPC_HORIZON
  #define ACTIVE_MPC_HORIZON 20
  #define MPC_SOLVER_LABEL "ltv_unicycle_native"
  #define MPC_NUM_DECISION_VARIABLES 0
  #define MPC_NUM_PARAMETERS 0

#else
  #error "Invalid ACTIVE_MPC_STACK selected."
#endif

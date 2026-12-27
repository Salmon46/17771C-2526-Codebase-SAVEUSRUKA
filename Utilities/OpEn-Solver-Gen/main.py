from pathlib import Path

import casadi.casadi as cs
import opengen as og

WORKSPACE_DIR = Path(__file__).resolve().parent / "vex_mpc_workspace"

def build_config():
    return og.config.BuildConfiguration()\
        .with_build_directory(str(WORKSPACE_DIR))\
        .with_build_mode(og.config.BuildConfiguration.RELEASE_MODE)\
        .with_build_c_bindings(True)

def stack3():
    # --- 1. Architecture Dimensions ---
    horizons = [20, 40, 60] # The N values to test
    nx = 3    # State: [x, y, theta]
    nu = 2    # Input: [v, omega]
    n_ref = 6 # Ref: [x, y, theta, v, omega, curvature]
    dt = 0.02 

    for N in horizons:
        print(f"--- Generating Stack 3 (LTV) for N={N} ---")
        
        # --- 2. Decision Variables ---
        u_seq = cs.SX.sym('u_seq', nu * N) # Normalized inputs [-1.0, 1.0]

        # --- 3. Parameters ---
        p_current_state = cs.SX.sym('p_curr', nx)
        p_ref_full = cs.SX.sym('p_ref_full', n_ref * N) 

        p_Q = cs.SX.sym('p_Q', nx)
        p_R = cs.SX.sym('p_R', nu)
        p_QN = cs.SX.sym('p_QN', nx)

        p_v_max = cs.SX.sym('p_v_max', 1)
        p_w_max = cs.SX.sym('p_w_max', 1)

        p = cs.vertcat(p_current_state, p_ref_full, p_Q, p_R, p_QN, p_v_max, p_w_max)

        # --- 4. Cost Function & LTV Model ---
        x_k = p_current_state - p_ref_full[0:3] 
        cost = 0

        Q = cs.diag(p_Q)
        R = cs.diag(p_R)
        QN = cs.diag(p_QN)

        for k in range(N):
            ref_x, ref_y, ref_theta, ref_v, ref_w, ref_curv = cs.vertsplit(p_ref_full[k*n_ref : (k+1)*n_ref])
            
            u_norm = u_seq[k*nu : (k+1)*nu]
            v_phys = u_norm[0] * p_v_max
            w_phys = u_norm[1] * p_w_max
            u_phys = cs.vertcat(v_phys, w_phys)
            
            delta_u = u_phys - cs.vertcat(ref_v, ref_w)
            
            cost += cs.mtimes([x_k.T, Q, x_k]) + cs.mtimes([delta_u.T, R, delta_u])
            
            A_k = cs.SX.eye(3)
            A_k[0, 2] = -ref_v * cs.sin(ref_theta) * dt
            A_k[1, 2] =  ref_v * cs.cos(ref_theta) * dt
            
            B_k = cs.SX.zeros(3, 2)
            B_k[0, 0] = cs.cos(ref_theta) * dt
            B_k[1, 0] = cs.sin(ref_theta) * dt
            B_k[2, 1] = dt
            
            x_k = cs.mtimes(A_k, x_k) + cs.mtimes(B_k, delta_u)

        cost += cs.mtimes([x_k.T, QN, x_k]) 

        # --- 5. Constraints & Generation ---
        bounds = og.constraints.Rectangle([-1.0, -1.0] * N, [1.0, 1.0] * N)
        problem = og.builder.Problem(u_seq, p, cost).with_constraints(bounds)

        # Append the N value to the optimizer name to keep them separate
        meta = og.config.OptimizerMeta().with_optimizer_name(f"stack3_ltv_rich_N{N}")
        solver_config = og.config.SolverConfiguration().with_tolerance(1e-4).with_max_outer_iterations(5)
            
        builder = og.builder.OpEnOptimizerBuilder(problem, meta, build_config(), solver_config)
        builder.build()

    print("All Stack 3 variations generated successfully!")

def stack4():
    # --- 1. Architecture Dimensions ---
    horizons = [20, 40, 60] # The N values to test
    nx = 3    
    nu = 2    
    n_ref = 6 
    dt = 0.02 

    for N in horizons:
        print(f"--- Generating Stack 4 (NMPC) for N={N} ---")
        
        # --- 2. Decision Variables ---
        u_seq = cs.SX.sym('u_seq', nu * N) 

        # --- 3. Parameters ---
        p_current_state = cs.SX.sym('p_curr', nx)
        p_ref_full = cs.SX.sym('p_ref_full', n_ref * N) 

        p_Q = cs.SX.sym('p_Q', nx)
        p_R = cs.SX.sym('p_R', nu)
        p_QN = cs.SX.sym('p_QN', nx)

        p_v_max = cs.SX.sym('p_v_max', 1)
        p_w_max = cs.SX.sym('p_w_max', 1)

        p = cs.vertcat(p_current_state, p_ref_full, p_Q, p_R, p_QN, p_v_max, p_w_max)

        # --- 4. Cost Function & NMPC Model ---
        X_k = p_current_state 
        cost = 0

        Q = cs.diag(p_Q)
        R = cs.diag(p_R)
        QN = cs.diag(p_QN)

        for k in range(N):
            ref_slice = p_ref_full[k*n_ref : (k+1)*n_ref]
            ref_state = ref_slice[0:3]
            ref_u = ref_slice[3:5] 
            
            u_norm = u_seq[k*nu : (k+1)*nu]
            v_phys = u_norm[0] * p_v_max
            w_phys = u_norm[1] * p_w_max
            u_phys = cs.vertcat(v_phys, w_phys)
            
            err_state = X_k - ref_state
            err_u = u_phys - ref_u 
            
            cost += cs.mtimes([err_state.T, Q, err_state]) + cs.mtimes([err_u.T, R, err_u])
            
            x_next = X_k[0] + v_phys * cs.cos(X_k[2]) * dt
            y_next = X_k[1] + v_phys * cs.sin(X_k[2]) * dt
            theta_next = X_k[2] + w_phys * dt
            X_k = cs.vertcat(x_next, y_next, theta_next)

        err_terminal = X_k - p_ref_full[(N-1)*n_ref : (N-1)*n_ref + 3]
        cost += cs.mtimes([err_terminal.T, QN, err_terminal]) 

        # --- 5. Constraints & Generation ---
        bounds = og.constraints.Rectangle([-1.0, -1.0] * N, [1.0, 1.0] * N)
        problem = og.builder.Problem(u_seq, p, cost).with_constraints(bounds)

        meta = og.config.OptimizerMeta().with_optimizer_name(f"stack4_nmpc_rich_N{N}")
        solver_config = og.config.SolverConfiguration().with_tolerance(1e-4).with_max_outer_iterations(5)
            
        builder = og.builder.OpEnOptimizerBuilder(problem, meta, build_config(), solver_config)
        builder.build()

    print("All Stack 4 variations generated successfully!")

def stack6():
    # --- 1. Architecture Dimensions ---
    horizons = [20, 40, 60] # The N values to test
    nx = 5    # State: [x, y, theta, v, omega]
    nu = 2    # Input: [a_v, a_w] 
    n_ref = 6 # Ref: [x, y, theta, v, omega, curvature]
    dt = 0.02 

    for N in horizons:
        print(f"--- Generating Stack 6 (Full Dynamics) for N={N} ---")
        
        # --- 2. Decision Variables ---
        u_seq = cs.SX.sym('u_seq', nu * N) # Physical inputs, NOT normalized

        # --- 3. Parameters ---
        p_current_state = cs.SX.sym('p_curr', nx)
        p_ref_full = cs.SX.sym('p_ref_full', n_ref * N) 

        # Tunable Cost Weights
        p_Q = cs.SX.sym('p_Q', nx)
        p_R = cs.SX.sym('p_R', nu)
        p_QN = cs.SX.sym('p_QN', nx)

        p = cs.vertcat(p_current_state, p_ref_full, p_Q, p_R, p_QN)

        # --- 4. Cost Function & NMPC Model ---
        X_k = p_current_state 
        cost = 0

        Q = cs.diag(p_Q)
        R = cs.diag(p_R)
        QN = cs.diag(p_QN)

        for k in range(N):
            ref_state = p_ref_full[k*n_ref : k*n_ref + 5]
            u_act = u_seq[k*nu : (k+1)*nu]
            
            err_state = X_k - ref_state
            
            # Cost calculated directly on physical inputs
            cost += cs.mtimes([err_state.T, Q, err_state]) + cs.mtimes([u_act.T, R, u_act])
            
            # Nonlinear Kinematics over 5 states
            x_next = X_k[0] + X_k[3] * cs.cos(X_k[2]) * dt
            y_next = X_k[1] + X_k[3] * cs.sin(X_k[2]) * dt
            theta_next = X_k[2] + X_k[4] * dt
            v_next = X_k[3] + u_act[0] * dt
            omega_next = X_k[4] + u_act[1] * dt
            
            X_k = cs.vertcat(x_next, y_next, theta_next, v_next, omega_next)

        err_terminal = X_k - p_ref_full[(N-1)*n_ref : (N-1)*n_ref + 5]
        cost += cs.mtimes([err_terminal.T, QN, err_terminal]) 

        # --- 5. Constraints & Generation ---
        bounds = og.constraints.Rectangle([-60.0, -3.0] * N, [60.0, 3.0] * N)
        problem = og.builder.Problem(u_seq, p, cost).with_constraints(bounds)

        meta = og.config.OptimizerMeta().with_optimizer_name(f"stack6_nmpc_full_N{N}")
        solver_config = og.config.SolverConfiguration().with_tolerance(1e-4).with_max_outer_iterations(5)
            
        builder = og.builder.OpEnOptimizerBuilder(problem, meta, build_config(), solver_config)
        builder.build()

    print("All Stack 6 variations generated successfully!")

if __name__ == "__main__":
    stack3()
    stack4()
    stack6()

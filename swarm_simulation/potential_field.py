import numpy as np

d_0 = 0.01      # 1cm
k_a = 15      # tunning value k_alpha
def attr_f(p: np.ndarray, p_g: np.ndarray):
    d = np.linalg.norm(p - p_g)
    if d <= d_0:
        p_n = - 2 * k_a * (p - p_g)
    else:
        p_n = - 2 * k_a * (d_0 / d) * (p - p_g)
    return p_n

rho_0 = 0.13    # 13cm, must be larger than the safe distance
k_r = 3e-3
def rep_f(p_f: np.ndarray, index: int):
    p = p_f[index].reshape(1, -1)
    p_co = np.concatenate((p_f[:index], p_f[index+1:]))
    rho = np.linalg.norm(p - p_co, axis=1).reshape(-1, 1)
    p_n = np.where(rho <= rho_0,
            k_r * ((1/rho - 1/rho_0).reshape(-1, 1) * (p - p_co)) / rho**3, 0)
    return p_n.sum(axis=0)

"Assume input as (N, 3)"
def potential_field(n_pos: np.ndarray, n_goal: np.ndarray):
    n = n_pos.shape[0]
    p_d = []
    for i in range(n):
        p_a = attr_f(n_pos[i,:-1], n_goal[i,:-1])
        p_r = rep_f(n_pos[:,:-1], i)
        p_d.append(p_a + p_r)

    return np.asarray(p_d)

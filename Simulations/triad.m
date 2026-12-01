function R_IB = triad(v1b, v2b, v1i, v2i, q_previous)
eps_val = 1e-9;

v1b = v1b(:); v2b = v2b(:); v1i = v1i(:); v2i = v2i(:);
assert(all([numel(v1b),numel(v2b),numel(v1i),numel(v2i)]==3), ...
    'All inputs must be 3-element vectors.');

n1b = norm(v1b); n1i = norm(v1i);
nc_b = norm(cross(v1b, v2b));
nc_i = norm(cross(v1i, v2i));

if any(~isfinite([v1b; v2b; v1i; v2i])) || n1b < eps_val || n1i < eps_val || ...
        nc_b < eps_val || nc_i < eps_val
    q_previous = q_previous(:);
    if numel(q_previous) == 4 && all(isfinite(q_previous)) && norm(q_previous) > eps_val
        q_previous = q_previous / norm(q_previous);
        w = q_previous(1);
        x = q_previous(2);
        y = q_previous(3);
        z = q_previous(4);
        R_IB = [1 - 2*(y*y + z*z), 2*(x*y - z*w), 2*(x*z + y*w); ...
                2*(x*y + z*w), 1 - 2*(x*x + z*z), 2*(y*z - x*w); ...
                2*(x*z - y*w), 2*(y*z + x*w), 1 - 2*(x*x + y*y)];
    else
        R_IB = eye(3);
    end
    return
end

q_b = v1b / n1b;
q_i = v1i / n1i;
c_b = cross(v1b, v2b);
c_i = cross(v1i, v2i);
r_b = c_b / nc_b;
r_i = c_i / nc_i;

s_b = cross(q_b, r_b);
s_i = cross(q_i, r_i);

M_b = [q_b, r_b, s_b];
M_i = [q_i, r_i, s_i];

R_IB = M_i * M_b';
end

 
syms t1 t2 t3 t4 t5 t6
syms i
t = [t1 t2-sym(pi)/2 t3 t4 t5 t6];

function T = DH_HTM(a, al, d, t, i)
        T = [cos(t(i)), -sin(t(i))*cos(al(i)), sin(t(i))*sin(al(i)), a(i)*cos(t(i));
             sin(t(i)), cos(t(i))*cos(al(i)), -cos(t(i))*sin(al(i)), a(i)*sin(t(i));
             0, sin(al(i)), cos(al(i)), d(i);
             0, 0, 0, 1];

end

syms d1 d4 d6
syms a1 a2

a = [a1 a2 0 0 0 0];
al = [-sym(pi)/2 0 -sym(pi)/2 sym(pi)/2 -sym(pi)/2 0];
d = [d1 0 0 d4 0 d6];

A1 = DH_HTM(a, al, d, t, 1); % H0_1
A2 = DH_HTM(a, al, d, t, 2); % H1_2
A3 = DH_HTM(a, al, d, t, 3); % H2_3
A4 = DH_HTM(a, al, d, t, 4); % H3_4
A5 = DH_HTM(a, al, d, t, 5); % H4_5
A6 = DH_HTM(a, al, d, t, 6); % H5_6

H0_1 = simplify(A1)
H0_2 = simplify(A1*A2)
H0_3 = simplify(A1*A2*A3)
H0_4 = simplify(A1*A2*A3*A4)
H0_5 = simplify(A1*A2*A3*A4*A5)
H0_6 = simplify(A1*A2*A3*A4*A5*A6)


latex(H0_1)
latex(H0_2)
latex(H0_3)
latex(H0_4)
latex(H0_5)
latex(H0_6)


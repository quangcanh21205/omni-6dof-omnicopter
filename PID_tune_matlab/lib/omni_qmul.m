function r = omni_qmul(a, b)
%OMNI_QMUL Hamilton quaternion product a (x) b, q = [qw qx qy qz]'.
%#codegen
r = [a(1)*b(1) - a(2:4)'*b(2:4);
     a(1)*b(2:4) + b(1)*a(2:4) + cross(a(2:4), b(2:4))];
end

function xdot = dynamics(x, T, Alph, Bet, Rcs)

xdot = [0 0 0 0 0 0 0 0 0 0 0 0];

m = 1.369;
g = 9.81;
L = 0.15;
Ixx = 0.023;
Iyy = 0.024;
Izz = 0.005;

pn = x(1);
pe = x(2);
pd = x(3);
u = x(4);
v = x(5);
w = x(6);
Phi = x(7);
Theta = x(8);
Psi = x(9);
p = x(10);
q = x(11);
r = x(12);

%p_n
xdot(1) = cos(Theta)*cos(Psi)*u + (sin(Phi)*sin(Theta)*cos(Psi) - cos(Phi)*sin(Psi))*v + (cos(Phi)*sin(Theta)*cos(Psi) + sin(Phi)*sin(Psi))*w;
%p_e
xdot(2) = cos(Theta)*sin(Psi)*u + (sin(Phi)*sin(Theta)*sin(Psi) + cos(Phi)*cos(Psi))*v + (cos(Phi)*sin(Theta)*sin(Psi) - sin(Phi)*cos(Psi))*w;
%h
xdot(3) = -(sin(Theta)*u - sin(Phi)*cos(Theta)*v - cos(Phi)*cos(Theta)*w);
%u
xdot(4) = r*v - q*w + (T*sin(Bet)*cos(Alph) - m*g*sin(Theta))/m;
%v
xdot(5) = p*w - r*u + (-T*sin(Alph)*cos(Bet) + m*g*cos(Theta)*sin(Phi))/m;
%w
xdot(6) = q*u - p*v + (-T*cos(Alph)*cos(Bet) + m*g*cos(Theta)*cos(Phi))/m;
%phi 
xdot(7) = p + sin(Phi)*tan(Theta)*q + cos(Phi)*tan(Theta)*r;
%theta
xdot(8) = cos(Phi)*q - sin(Phi)*r;
%psi
xdot(9) =  (sin(Phi)/cos(Theta))*q + (cos(Phi)/cos(Theta))*r;
%p
xdot(10) = (Iyy - Izz)*q*r/Ixx + (L*T*sin(Alph)*cos(Bet))/Ixx;
%q
xdot(11) = (Izz - Ixx)*p*r/Iyy - (L*T*sin(Bet)*cos(Alph))/Iyy;
%r
xdot(12) = (Ixx - Iyy)*p*q/Izz + Rcs/Izz;
end


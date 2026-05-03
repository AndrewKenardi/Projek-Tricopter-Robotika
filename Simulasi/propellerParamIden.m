rho = 1.21;
R = 0.06477;

T = RPMVThrust{:,"Thrust_kgf_"} * 9.80665;
Torque = RPMVTorque{:,"Torque_N_m_"};
omega = RPMVThrust{:,"RotationSpeed_rpm_"} * 2*pi/60;

model = @(Ct, omega) Ct * rho * pi * R^4 .* omega.^2;
model1 = @(Cq, omega) Cq * rho * pi * R^2 * omega.* abs(omega) * R^3
Ct0 = 0.01;
Cq0 = 0.0001;

Ctlsq = lsqcurvefit(model, Ct0, omega, T);
Cqlsq = lsqcurvefit(model1, Cq0, omega, Torque)
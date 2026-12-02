function [duty, sector, T1, T2, T0] = svpwm_duty(ang, m)
% SVPWM_DUTY  Sector identification, dwell times and leg duty cycles.
%
%   [duty, sector, T1, T2, T0] = svpwm_duty(ang, m)
%
%   ang     electrical angle [rad], any length (row or column)
%   m       modulation index  m = sqrt(3)*|Vref|/Vdc, 0 <= m < 1.1547
%
%   duty   3 x N leg duty cycles in [0,1] for phases a,b,c
%   sector 1 x N sector number 1..6
%   T1,T2  active vector dwell times, per unit of the carrier period Ts
%   T0     zero vector time (V0 + V7), per unit of Ts
%
% Dwell equations, with theta the angle measured from the sector start:
%       T1 = m*sin(pi/3 - theta)      (vector k)
%       T2 = m*sin(theta)             (vector k+1)
%       T0 = 1 - T1 - T2              (V0 = 000 and V7 = 111)
% The two active vectors of sector k are V(k) and V(k+1), where
%       V1 = 100  V2 = 110  V3 = 010  V4 = 011  V5 = 001  V6 = 101
%
% Leg duties are formed by adding the half zero-vector time T0/2 (carrier
% centre) to the active intervals in which each leg is high:
%   sector 1: da = T1+T2+T0/2  db = T2+T0/2     dc = T0/2
%   sector 2: da = T1+T0/2     db = T1+T2+T0/2  dc = T0/2
%   sector 3: da = T0/2        db = T1+T2+T0/2  dc = T2+T0/2
%   sector 4: da = T0/2        db = T1+T0/2     dc = T1+T2+T0/2
%   sector 5: da = T2+T0/2     db = T0/2        dc = T1+T2+T0/2
%   sector 6: da = T1+T2+T0/2  db = T0/2        dc = T1+T0/2
% This is the same table that fpga_verilog/svpwm_generator.v implements.

  sector = floor(mod(ang, 2*pi)/(pi/3)) + 1;
  sector = min(max(sector, 1), 6);
  theta  = mod(ang, 2*pi) - (sector-1)*pi/3;      % 0..pi/3 inside the sector

  T1 = m*sin(pi/3 - theta);
  T2 = m*sin(theta);
  T0 = 1 - T1 - T2;

  % Overmodulation mode 1: the reference leaves the inscribed circle, so the
  % active times no longer fit in Ts.  Scale them back onto the hexagon edge
  % and spend no time on the zero vectors.
  over = (T1 + T2) > 1;
  if any(over)
      s = ones(size(T1));
      s(over) = 1./(T1(over) + T2(over));
      T1 = T1.*s;
      T2 = T2.*s;
      T0 = max(1 - T1 - T2, 0);
  end

  duty = zeros(3, numel(ang));
  h0   = T0/2;
  for s = 1:6
      k = (sector == s);
      switch s
          case 1
              duty(1,k) = T1(k)+T2(k)+h0(k); duty(2,k) = T2(k)+h0(k); duty(3,k) = h0(k);
          case 2
              duty(1,k) = T1(k)+h0(k); duty(2,k) = T1(k)+T2(k)+h0(k); duty(3,k) = h0(k);
          case 3
              duty(1,k) = h0(k); duty(2,k) = T1(k)+T2(k)+h0(k); duty(3,k) = T2(k)+h0(k);
          case 4
              duty(1,k) = h0(k); duty(2,k) = T1(k)+h0(k); duty(3,k) = T1(k)+T2(k)+h0(k);
          case 5
              duty(1,k) = T2(k)+h0(k); duty(2,k) = h0(k); duty(3,k) = T1(k)+T2(k)+h0(k);
          case 6
              duty(1,k) = T1(k)+T2(k)+h0(k); duty(2,k) = h0(k); duty(3,k) = T1(k)+h0(k);
      end
  end
end

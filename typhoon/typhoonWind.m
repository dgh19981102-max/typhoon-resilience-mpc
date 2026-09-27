function [V, st] = typhoonWind(ty, dp0, xy, t)
% TYPHOONWIND  Holland (1980) parametric typhoon wind field + forward-motion asymmetry + landfall decay
%   ty  : cfg.typhoon parameters
%   dp0 : central pressure deficit at landfall (Pa)
%   xy  : N x 2 positions (km)
%   t   : time (h)
%   V   : N x 1 10-min mean wind speed at conductor height (m/s)
%   st  : storm state (centre, pressure deficit, Rmax, B)
%
%   Gradient wind:  Vg(r) = sqrt( B*dp/rho*(Rm/r)^B*exp(-(Rm/r)^B) + (r f/2)^2 ) - r f/2
%   Rmax  :  ln Rmax = 3.015 - 6.291e-5*dp^2 + 0.0337*lat   (Vickery 2000, dp:hPa)
%   B     :  B = 1.881 - 0.00557*Rmax - 0.01097*lat          (Vickery & Wadhera 2008)
%   Landfall decay: dp(t) = dp0*exp(-a*(t - tLand)), t > tLand     (Vickery 2005)

hd = ty.heading*pi/180;
u  = [cos(hd), sin(hd)];
center = ty.landfallXY + ty.speed*(t - ty.tLand)*u;

if t <= ty.tLand
    dp = dp0;
else
    dp = dp0*exp(-ty.decay*(t - ty.tLand));
end
dph  = dp/100;
Rmax = exp(3.015 - 6.291e-5*dph^2 + 0.0337*ty.lat);          % km
B    = min(max(1.881 - 0.00557*Rmax - 0.01097*ty.lat, 0.8), 2.2);
fc   = 2*7.292e-5*sin(ty.lat*pi/180);

d  = xy - center;
r  = max(sqrt(sum(d.^2,2)), 0.5);                            % km
rm = r*1000;
x  = (Rmax./r).^B;
Vg = sqrt(B*dp/ty.rho .* x .* exp(-x) + (rm*fc/2).^2) - rm*fc/2;

% Forward-motion asymmetry: stronger winds right of the track (northern hemisphere)
vt   = ty.speed/3.6;                                          % m/s
ang  = atan2(d(:,2), d(:,1)) - hd;                            % bearing relative to the track
asym = 0.5*vt*(-sin(ang)) .* (Rmax./r).^0.5;                 % positive on the right side (ang = -90 deg)
asym = asym .* min(1, r/Rmax);

V = ty.surfaceFactor*Vg + asym;
V = V * (ty.zLine/10)^ty.alphaZ;
V = max(V, 0);

st.center = center; st.dp = dp; st.Rmax = Rmax; st.B = B;
end

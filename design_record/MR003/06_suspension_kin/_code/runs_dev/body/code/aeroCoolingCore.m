function r = aeroCoolingCore(Vf, c, Tair_K, Tw_K, mw_kgps)
%AEROCOOLINGCORE Heat rejection and air pressure drop of a louvered-fin flat-tube radiator core (21 Nov 2026).
%
%   r = aeroCoolingCore(Vf, c, Tair_K, Tw_K, mw_kgps)
%   Vf     face (approach) air speed, m/s;  c core struct (aeroCoolingDefaults: .Fp .Lp .th_deg .Fl .Fd .Ll .Dm .df .tw,
%          .W .H face width / height, m);  Tair_K air inlet, Tw_K coolant inlet temperature, mw_kgps coolant flow
% OUTPUT r: .Q (W), .dP (Pa, core friction), .eps, .UA (W/K), .h (air-side W/m^2K), .j, .f, .ReLp, .Vc, .sigma, .Tout_K
% METHOD (effectiveness-NTU, Incropera & DeWitt ch. 11; Kays & London, "Compact Heat Exchangers", core friction):
%   air side   Chang & Wang (1997, Int. J. Heat Mass Transfer 40(3)) louvered-fin j-factor, Re on the louver pitch at the
%              minimum-flow-area speed:  j = Re^-0.49 (th/90)^0.27 (Fp/Lp)^-0.14 (Fl/Lp)^-0.29 (Fd/Lp)^-0.23
%              (Ll/Lp)^0.68 (Tp/Lp)^-0.28 (df/Lp)^-0.05   [97 % of 91 cores within +-25 %]
%              friction factor: Kim & Bullard (2002, Int. J. Refrigeration 25) f = Re^-0.781 (th/90)^0.444
%              (Fp/Lp)^-1.682 (Fl/Lp)^-1.22 (Fd/Lp)^0.818 (Ll/Lp)^1.97  [exponents as recalled, NOT checked against the
%              paper text here; dP = f (A/Ac) rho Vc^2 / 2 is checked in the tests against the 100-250 Pa at 5 m/s of
%              automotive cores]
%   fins       straight-fin efficiency tanh(mL)/(mL), aluminium k 200 W/mK, L = Fl / 2
%   coolant    plain water (FS T 7.2.1), Gnielinski / laminar Nu 7.5 in the flat-tube channels
%   exchanger  cross flow, both fluids unmixed: eps = 1 - exp(NTU^0.22 (exp(-Cr NTU^0.78) - 1) / Cr)
if nargin < 3 || isempty(Tair_K), Tair_K = 318.15; end
if nargin < 4 || isempty(Tw_K), Tw_K = 373.15; end
if nargin < 5 || isempty(mw_kgps), mw_kgps = 0.65; end
Tf = Tair_K + 10;                                                       % film-ish air temperature
rho = 101325 / (287.05 * Tf); mu = 1.716e-5 * (Tf / 273.15)^1.5 * (273.15 + 110.4) / (Tf + 110.4);
ka = 0.0241 * (Tf / 273.15)^0.81; cp = 1007; Pr = mu * cp / ka;
Tp = c.Fl + c.Dm;
sigma = (c.Fl / Tp) * (1 - c.df / c.Fp);                                % free-flow / face area
Afin = 2 * c.Fd * c.Fl / (Tp * c.Fp); Atube = 2 * c.Fd / Tp * (1 - c.df / c.Fp);   % air-side area per face area
Af = c.W * c.H; Aa = (Afin + Atube) * Af;
Vf = max(Vf, 1e-4); Vc = Vf / sigma; Re = rho * Vc * c.Lp / mu;
j = Re^-0.49 * (c.th_deg / 90)^0.27 * (c.Fp / c.Lp)^-0.14 * (c.Fl / c.Lp)^-0.29 * (c.Fd / c.Lp)^-0.23 * (c.Ll / c.Lp)^0.68 * (Tp / c.Lp)^-0.28 * (c.df / c.Lp)^-0.05;
f = Re^-0.781 * (c.th_deg / 90)^0.444 * (c.Fp / c.Lp)^-1.682 * (c.Fl / c.Lp)^-1.22 * (c.Fd / c.Lp)^0.818 * (c.Ll / c.Lp)^1.97;
h = j * rho * Vc * cp / Pr^(2/3);
m = sqrt(2 * h / (200 * c.df)); L = c.Fl / 2; ef = tanh(m * L) / (m * L); eo = 1 - Afin / (Afin + Atube) * (1 - ef);
N = c.H / Tp; a = c.Dm - 2 * c.tw; b = c.Fd - 2 * c.tw; Ach = a * b; Dh = 2 * a * b / (a + b);
Vw = mw_kgps / (965 * N * Ach); Rew = Vw * Dh / 3.2e-7; Prw = 1.96; kw = 0.675;
if Rew > 2300, fw = (0.79 * log(Rew) - 1.64)^-2; Nu = (fw / 8) * (Rew - 1000) * Prw / (1 + 12.7 * sqrt(fw / 8) * (Prw^(2/3) - 1));
else, Nu = 7.5; end
hw = Nu * kw / Dh; Aw = N * 2 * (a + b) * c.W;
UA = 1 / (1 / (eo * h * Aa) + 1 / (hw * Aw));
Ca = rho * Vf * Af * cp; Cw = mw_kgps * 4190; Cmin = min(Ca, Cw); Cr = Cmin / max(Ca, Cw); NTU = UA / Cmin;
eps = 1 - exp((1 / Cr) * NTU^0.22 * (exp(-Cr * NTU^0.78) - 1));
Q = eps * Cmin * (Tw_K - Tair_K);
dP = f * ((Afin + Atube) / sigma) * 0.5 * rho * Vc^2;
r = struct('Q', Q, 'dP', dP, 'eps', eps, 'UA', UA, 'h', h, 'j', j, 'f', f, 'ReLp', Re, 'Vc', Vc, 'sigma', sigma, ...
    'Tout_K', Tair_K + Q / (rho * Vf * Af * cp), 'mdot', rho * Vf * Af, 'hw', hw, 'finEff', ef);
end

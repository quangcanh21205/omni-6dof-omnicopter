function P = omni_scenario(P, id)
%OMNI_SCENARIO Configure P for one of the three MIL test scenarios.
%   1  Translation steps X/Y/Z, attitude held level (ideal sensors)
%   2  Hold (0,0,1) while rolling to 90 deg, pitching to 90 deg and
%      flipping upside down (roll 180 deg) (ideal sensors)
%   3  3D trajectory tracking at 30 deg tilt with sensor noise, gyro bias,
%      wind (step + gust), +8 % mass / +10 % inertia plant mismatch
P.scn.id = id;
P.scn.att_seg = [1e9*ones(8, 1), zeros(8, 6)];
P.noise.enable = 0;
P.dist.enable = 0;
P.plant.m_scale = 1.0;
P.plant.J_scale = 1.0;
d = pi/180;
switch id
    case 1
        P.scn.Tend = 17;
    case 2
        P.scn.Tend = 27;
        P.scn.att_seg(1:6, :) = [ ...
             1  3  1 0 0    0   90*d;    % roll to 90
             5  7  1 0 0   90*d  0;      % back
             8 10  0 1 0    0   90*d;    % pitch to 90
            12 14  0 1 0   90*d  0;      % back
            15 18  1 0 0    0  180*d;    % flip upside down
            21 24  1 0 0  180*d  0];     % back
    case 3
        P.scn.Tend = 25;
        P.scn.att_seg(1:2, :) = [ ...
             2  4  1 1 0    0   30*d;    % tilt 30 deg about (1,1,0)
            18 20  1 1 0   30*d  0];
        P.noise.enable = 1;
        P.dist.enable = 1;
        P.plant.m_scale = 1.08;
        P.plant.J_scale = 1.10;
    otherwise
        error('omni_scenario:id', 'Unknown scenario %d.', id);
end
end

function prm = imu_params(grade)
% =========================================================================
%  PHẦN 2 (NGƯỜI 2) - THÔNG SỐ SAI SỐ IMU
% =========================================================================
%  Trả về thông số sai số cho gia tốc kế (acc) và con quay (gyro).
%    grade = 'ideal'    : không có sai số (dùng để tự kiểm tra)
%            'consumer' : IMU rẻ, cỡ loại trong điện thoại / drone đồ chơi
%            'tactical' : IMU công nghiệp, xịn hơn hàng chục lần
%
%  NGUỒN THAM CHIẾU DATASHEET (cơ sở chọn thông số):
%   - 'consumer' : tham chiếu InvenSense MPU-6050 (TDK InvenSense PS-MPU-6000A)
%                  • acc noiseDensity = 400 ug/sqrt(Hz) (đúng datasheet)
%                  • gyro noiseDensity = 0.005 dps/sqrt(Hz) (đúng datasheet)
%                  • turn-on bias (10–20 mg; 0.2–0.3 dps), scaleFactor 0.5%,
%                    misalign 0.5 deg phản ánh dung sai lắp ráp/hiệu chuẩn MEMS giá rẻ.
%   - 'tactical' : tham chiếu cấp MEMS công nghiệp/tactical (Analog Devices
%                  ADIS16490 / Sensonor STIM300): gyro bias ~5 deg/h, bias
%                  instability 0.5 deg/h, gyro noise 0.0015 dps/sqrt(Hz),
%                  acc noise ~30 ug/sqrt(Hz), scaleFactor 100 ppm (1e-4).
%
%  Ý nghĩa từng loại sai số (mỗi loại là 1 vector 1x3 cho 3 trục x,y,z):
%   bias            : lệch cố định                       [m/s^2] / [rad/s]
%   noiseDensity    : nhiễu trắng (rung lăn tăn)          [m/s^2/sqrt(Hz)] / [rad/s/sqrt(Hz)]
%                     (gyro: còn gọi là Angle Random Walk)
%   randomWalk      : bias trôi dần kiểu "bước ngẫu nhiên" [m/s^2*sqrt(Hz)] / [rad/s*sqrt(Hz)]
%   biasInstability : bias dao động chậm (mô hình Gauss-Markov) [m/s^2] / [rad/s]
%   biasTau         : thời gian tương quan của bias instability [s]
%   scaleFactor     : sai hệ số tỉ lệ (đo 1.00 thành 1.005)  [tỉ lệ, 0.005 = 0.5%]
%   misalign        : 3 trục lắp không vuông góc hoàn hảo   [rad]
% =========================================================================

g = 9.81; ug = 1e-6*g; mg = 1e-3*g; dps = pi/180;

switch lower(grade)
  case 'ideal'
    prm.acc  = mk(0,0,0,0,1,0,0);
    prm.gyro = mk(0,0,0,0,1,0,0);

  case 'consumer'                               % Tham chiếu: InvenSense MPU-6050
    prm.acc  = mk([15 -10 20]*mg, ...        % turn-on bias [15, -10, 20] mg
                  400*ug, ...                % noise density: 400 ug/sqrt(Hz) (datasheet)
                  20*ug, ...                 % random walk (VRW)
                  0.1*mg, 100, ...           % bias instability, tau = 100 s
                  0.005, ...                 % scale factor 0.5%
                  deg2rad(0.5));             % lệch trục 0.5 độ
    prm.gyro = mk([0.3 -0.2 0.25]*dps, ...   % turn-on bias [0.3, -0.2, 0.25] deg/s
                  0.005*dps, ...             % noise density: 0.005 dps/sqrt(Hz) (datasheet)
                  0.0005*dps, ...            % random walk (ARW)
                  0.003*dps, 100, ...        % bias instability, tau = 100 s
                  0.005, ...                 % scale factor 0.5%
                  deg2rad(0.5));             % lệch trục 0.5 độ

  case 'tactical'                               % Tham chiếu: ADIS16490 / STIM300
    prm.acc  = mk([1 -0.8 1.2]*mg, ...       % turn-on bias ~1 mg
                  30*ug, ...                 % noise density: 30 ug/sqrt(Hz)
                  1*ug, ...                  % random walk (VRW)
                  0.01*mg, 300, ...          % bias instability, tau = 300 s
                  1e-4, ...                  % scale factor 100 ppm
                  deg2rad(0.02));            % lệch trục 0.02 độ
    prm.gyro = mk([5 -4 6]*dps/3600, ...     % turn-on bias ~5 độ/giờ
                  0.0015*dps, ...            % noise density: 0.0015 dps/sqrt(Hz)
                  1e-5*dps, ...              % random walk (ARW)
                  0.5*dps/3600, 300, ...     % bias instability 0.5 deg/h, tau = 300 s
                  1e-4, ...                  % scale factor 100 ppm
                  deg2rad(0.02));            % lệch trục 0.02 độ

  otherwise
    error('grade phải là ideal / consumer / tactical');
end
prm.grade = lower(grade);
end

function s = mk(bias, nd, rw, bi, tau, sf, mis)
v = @(x) x(:)'.*ones(1,3);
s = struct('bias',v(bias), 'noiseDensity',v(nd), 'randomWalk',v(rw), ...
           'biasInstability',v(bi), 'biasTau',tau, 'scaleFactor',v(sf), 'misalign',mis);
end

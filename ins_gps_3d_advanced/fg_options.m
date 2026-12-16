function opts = fg_options(overrides)
% =========================================================================
%  CẤU HÌNH SIÊU THAM SỐ CHO FACTOR GRAPH 3D ADVANCED (fg_advanced.m)
% =========================================================================
%  Hỗ trợ đầy đủ chế độ chuẩn, Ablation Study (A0 -> A3), và chế độ bền vững
%  cho bộ dữ liệu thử thách từ các nhóm khác (blind test, burst outlier,
%  tần số IMU/GPS khác 100/1 Hz, không có pha đứng yên đầu, stop-and-go).
% =========================================================================

% --- Cấu trúc đồ thị ---
opts.nodeRate          = 1;            % tần số nút tối thiểu trong đoạn mất GPS [Hz]
opts.batch             = 10;           % số nút thêm mỗi đợt khởi tạo tăng dần

% --- Cải tiến 1: Ước lượng Bias IMU động (15 ẩn/nút) ---
opts.estimateBias      = true;         % true: 15 ẩn/nút; false: 9 ẩn (như Baseline)
opts.initBiasFromStill = true;         % tự phát hiện đoạn đứng yên đầu để khởi tạo bg
opts.biasRWSafety      = 5.0;          % hệ số an toàn cho độ mềm Bias Random-Walk
opts.priorBiasAccSigma = 0.3;          % độ rộng prior ba nút đầu [m/s^2]
opts.priorBiasGyrSigma = deg2rad(1.0); % độ rộng prior bg nút đầu [rad/s]
opts.repreintThreshA   = 0.05;         % ngưỡng chênh lệch ba để tích phân lại [m/s^2]
opts.repreintThreshG   = deg2rad(0.1); % ngưỡng chênh lệch bg để tích phân lại [rad/s]

% --- Cải tiến 2: Robust Kernel (IRLS: Huber rộng dựng khung -> Huber -> Cauchy/DCS) ---
% Residual GPS là vector 3D nên ||r||^2 ~ chi2(3) (95% điểm sạch có u <= 2.80).
opts.robustKernel      = 'cauchy';     % 'none' | 'huber' | 'cauchy' | 'dcs'
opts.batchHuberDelta   = 8.0;          % Huber rộng trong pha dựng khung (chống burst outlier 50-100 m)
opts.huberWarmup       = 3;            % số vòng LM đầu chạy Huber khi chọn Cauchy/DCS
opts.huberDelta        = 3.0;          % ngưỡng c 3D của Huber
opts.cauchyDelta       = 4.0;          % ngưỡng c 3D của Cauchy
opts.dcsPhi            = 12.0;         % tham số Phi của DCS (3D: u^2 ~ chi2(3))

% --- Cải tiến 3: Bù Lever-Arm, ZUPT & tùy chọn vận tốc GPS ---
opts.useLeverArm       = true;         % bù p_k + R_k * leverArm trong GPS factor
opts.useZupt           = false;        % bật nhân tử vận tốc = 0 khi phát hiện xe dừng giữa đường
opts.zuptSigma         = 0.05;         % độ lệch chuẩn ZUPT [m/s]
opts.useGpsVel         = false;        % công tắc phụ cho GPS Velocity factor (mặc định tắt)

% --- Cải tiến 4: Biên tin cậy 3-sigma ---
opts.computeCov        = true;         % tính P = (J'*J)^-1 để vẽ biên 3-sigma

% --- Bộ giải Levenberg-Marquardt ---
opts.maxIter           = 35;           % số vòng LM tối đa lần giải toàn cục
opts.batchIter         = 8;            % số vòng LM mỗi đợt xây tăng dần
opts.lambdaInit        = 1e-4;         % hệ số damping ban đầu
opts.tolRel            = 1e-6;         % ngưỡng dừng tương đối

% --- Đầu ra ---
opts.saveTag           = 'fg_advanced'; % tiền tố tên file kết quả (.csv, .png)
opts.plotDir           = '';            % thư mục lưu ảnh (rỗng = lưu ngay trong folder dataset)
opts.saveOutputs       = true;          % có lưu file .csv không
opts.makePlots         = true;          % có vẽ và lưu hình không
opts.verbose           = true;          % in kết quả ra Command Window

if nargin >= 1 && isstruct(overrides)
  f = fieldnames(overrides);
  for i = 1:numel(f)
    opts.(f{i}) = overrides.(f{i});
  end
end
end

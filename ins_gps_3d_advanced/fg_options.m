function opts = fg_options(overrides)
% =========================================================================
%  CẤU HÌNH SIÊU THAM SỐ CHO FACTOR GRAPH 3D ADVANCED (fg_advanced.m)
% =========================================================================
%  Tách toàn bộ công tắc và siêu tham số ra đây để dễ tinh chỉnh và chạy
%  Ablation Study (A0 -> A3).
%
%  Ví dụ:
%    opts = fg_options();                                % Full Advanced (A3)
%    opts = fg_options(struct('estimateBias', false));   % Tắt bias
% =========================================================================

% --- Cấu trúc đồ thị ---
opts.nodeRate          = 1;            % số nút trạng thái mỗi giây [Hz]
opts.batch             = 10;           % số nút thêm mỗi đợt khởi tạo tăng dần

% --- Cải tiến 1: Ước lượng Bias IMU động (15 ẩn/nút) ---
opts.estimateBias      = true;         % true: 15 ẩn/nút; false: 9 ẩn (như Baseline)
opts.initBiasFromStill = true;         % khởi tạo bg từ đoạn đứng yên đầu (tStill)
opts.biasRWSafety      = 5.0;          % hệ số an toàn cho độ mềm Bias Random-Walk
opts.priorBiasAccSigma = 0.3;          % độ rộng prior ba nút đầu [m/s^2] (~30 mg)
opts.priorBiasGyrSigma = deg2rad(1.0); % độ rộng prior bg nút đầu [rad/s]
opts.repreintThreshA   = 0.05;         % ngưỡng chênh lệch ba để tích phân lại [m/s^2]
opts.repreintThreshG   = deg2rad(0.1); % ngưỡng chênh lệch bg để tích phân lại [rad/s]

% --- Cải tiến 2: Robust Kernel (IRLS: L2 dựng khung -> Huber warmup -> Cauchy) ---
% Lưu ý: residual GPS là vector 3D nên ||r||^2 ~ chi2(3) (95% điểm tốt có u <= 2.80),
% vì vậy ngưỡng 3D chuẩn là huberDelta = 3.0, cauchyDelta = 4.0 (không dùng ngưỡng 1D).
opts.robustKernel      = 'cauchy';     % 'none' | 'huber' | 'cauchy'
opts.huberWarmup       = 3;            % số vòng LM đầu chạy Huber khi chọn Cauchy
opts.huberDelta        = 3.0;          % ngưỡng c 3D của Huber (giữ >95% điểm tốt)
opts.cauchyDelta       = 4.0;          % ngưỡng c 3D của Cauchy (cắt mạnh outlier 15-40 m)

% --- Cải tiến 3: Bù Lever-Arm (& tùy chọn vận tốc GPS) ---
opts.useLeverArm       = true;         % bù p_k + R_k * leverArm trong GPS factor
opts.useGpsVel         = false;        % công tắc phụ (mặc định tắt để giữ đồ thị gọn)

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
opts.saveOutputs       = true;          % có lưu file .csv vào thư mục dataset không
opts.makePlots         = true;          % có vẽ và lưu hình không
opts.verbose           = true;          % in kết quả ra Command Window

if nargin >= 1 && isstruct(overrides)
  f = fieldnames(overrides);
  for i = 1:numel(f)
    opts.(f{i}) = overrides.(f{i});
  end
end
end

function opts = fg_options(opts)
% =========================================================================
%  THÔNG SỐ MẶC ĐỊNH CỦA fg_fusion (trường nào đã có trong opts thì giữ nguyên)
% =========================================================================
if nargin < 1, opts = struct(); end
d.useBias   = true;     % ước lượng bias IMU
d.useVel    = true;     % dùng vận tốc GPS
d.useLever  = true;     % bù lever arm
d.useRobust = true;     % hàm phạt Cauchy chống outlier
d.useCorr   = true;     % mô hình sai số GPS trôi chậm

d.x0        = [];       % trạng thái đầu; [] = tự tính từ dữ liệu
d.sigR0     = [];       % [rad] độ tin cậy hướng ban đầu (1x3); [] = mặc định
d.sigP0     = [];       % [m]   độ tin cậy vị trí ban đầu (1x3); [] = mặc định
d.sigV0     = [];       % [m/s] độ tin cậy vận tốc ban đầu (1x3); [] = mặc định
d.tStill    = 4;        % [s] dùng để lấy trung bình lúc đứng yên (xe đứng yên 5 s đầu)
d.sigBg0    = 3e-4;     % [rad/s] độ tin cậy bias con quay ban đầu
d.sigBa0    = 0.3;      % [m/s^2] độ tin cậy bias gia tốc kế ban đầu
d.cauchy    = 2.5;      % ngưỡng hàm Cauchy (số lần sigma)
d.rwScaleAcc  = 3;      % bias gia tốc kế được phép đổi nhanh hơn datasheet bao nhiêu lần
d.rwScaleGyro = 30;     % tương tự, con quay

d.nodeRate  = 1;        % số nút mỗi giây
d.batch     = 10;       % mỗi đợt thêm bao nhiêu nút
d.maxIter   = 30;
d.outFile   = '';       % đường dẫn file est.csv cần ghi; '' = không ghi

d = merge(d, opts);
opts = d;
end

function d = merge(d, o)
fn = fieldnames(o);
for i = 1:numel(fn)
  if ~isfield(d, fn{i}), error('fg_options: không có thông số "%s"', fn{i}); end
  d.(fn{i}) = o.(fn{i});
end
end

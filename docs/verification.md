# Nghiệm thu dự án auboi10_rl

| Nội dung | Bằng chứng đã biết | Việc kiểm trên bản bàn giao |
|---|---|---|
| Mô hình AUBO i10, ros2_control, chuyển động 6 khớp và gắn–nhả | Source, cấu hình controller, scene Gazebo | Kiểm hai controller active, quan sát hộp được nâng/đặt/nhả |
| Gymnasium, MDP, PPO thật | train.py, config/train.yaml, checkpoint và log học | Nạp model, đối chiếu action phát lại, kiểm kích thước 34 → 3 |
| Quỹ đạo mượt và giới hạn khớp | planner.py, kinematics.py, reward.py, cơ chế kiểm đường đi | Dẫn một đoạn trace thật, ghi đơn vị q/v/a/jerk và khoảng cách đến biên |
| DR và Sim2Real | domain.py, observation.py, metadata của kịch bản | Xác nhận noise, latency, mass, friction; nêu giới hạn của đầu hút lý tưởng và phần cứng chưa thử |
| So sánh validation | Seed 5000–5019. Baseline 20/20, PPO nominal 19/20, PPO DR 19/20 theo tổng kết của đợt chạy | Đọc các bản ghi đi kèm và đối chiếu đủ seed trước khi công bố |
| Dừng đúng lý do | Seed 5000, tám ca đã đối chiếu | Lưu các bản ghi error, phase, fault; giữ riêng với tỷ lệ gắp thành công |
| Node ROS độc lập | Checkpoint DR, launch, bridge, adapter | Kiểm một lượt hoàn chỉnh trên clone; lưu SHA, seed và log. Ghi p50/p95/max từ timing thực |
| Test độc lập | Seed 10000 đạt 1/1 ở cả ba phương pháp. Dải kế hoạch 10000–10029 | Điền số lượt thực và bốn hình sau khi đợt đánh giá kết thúc |
| Bàn giao | README, mã, tài nguyên dựng demo và script kiểm | Clone sạch, quyền truy cập GitHub/Release, PDF, video và biên bản thực chạy |

### Dấu hiệu của tám ca kiểm lỗi

| Chế độ | Pha dừng đã ghi | Kết quả |
|---|---|---|
| remote_grasp | START | Từ chối gắn khi gap 210,00 mm, lateral 5,78 mm |
| stale_pose | START | Pose cũ của task_box |
| missing_pose | START | Hết thời gian khởi động, chỉ nhận tcp_link và goal |
| nan_pose | START | Pose/quaternion của task_box không hợp lệ |
| outside_goal | START | Đích ngoài vùng đặt hộp trên bàn |
| joint_limit | START | Góc nằm ngoài vùng giới hạn có dự phòng |
| timeout | GRASP | Hết thời gian chờ xác nhận attached |
| drop_joint | APPROACH | Watchdog dừng ở tuổi ROS 0,251 s và tuổi đồng hồ máy 0,499 s |

### Ghi sau khi thực hiện trên máy đích

- Ngày/giờ, phiên bản ROS, Python, SB3, SHA-256 và commit:
- Đường dẫn clone mới, overlay, kết quả STATIC_CHECK_OK/RUNTIME_CHECK_OK:
- Seed, trạng thái cuối, sai số XY/Z và thư mục log của lượt DEMO_CHECK_OK:
- Tổng validation / tổng test / lượt chưa có kết quả:
- Tệp PDF, bảng, hình, raw mẫu, video và URL Release:
- Điểm chưa đạt và hướng xử lý:

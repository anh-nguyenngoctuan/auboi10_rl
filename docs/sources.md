# Nguồn mô hình và phần mềm

- Hình học AUBO i10 lấy từ kho AuboRobot/aubo_description. Kiểm revision và SHA-256 trong scripts/fetch_description.py cùng danh sách checksum đặt cạnh script. Ghi revision đã dùng của bản cuối trong báo cáo. Giữ thông báo tác giả và điều kiện sử dụng của nhà cung cấp khi phân phối URDF/mesh. https://github.com/AuboRobot/aubo_description
- Môi trường học dùng Gymnasium. Thuật toán PPO và thao tác lưu/nạp policy sử dụng Stable-Baselines3. Mã của dự án xác định quan sát, hành động, reward, các pha và cách dùng đầu ra policy. https://gymnasium.farama.org/ · https://stable-baselines3.readthedocs.io/
- Điều khiển mô phỏng dùng ROS 2 Jazzy, ros2_control, JointTrajectoryController và Gazebo. https://docs.ros.org/en/jazzy/ · https://control.ros.org/jazzy/ · https://gazebosim.org/
- Kết quả đánh giá thuộc miền mô phỏng và cấu hình được ghi trong manifest. Triển khai phần cứng cần hiệu chuẩn TCP/cảm biến, thẩm định độ trễ và kiểm khả năng giữ vật của dụng cụ thực.

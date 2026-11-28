# Nguồn mô hình và phần mềm

- URDF và mesh của AUBO i10 lấy từ AuboRobot/aubo_description tại commit `47fa5e02fa873f27f7e812d31f31e3f4cf5e56b1`. Script tải mô hình đối chiếu SHA-256 của từng tệp trước khi dùng. URDF và mesh đi kèm thông báo tác giả và điều kiện sử dụng của nhà cung cấp khi phân phối lại. [Mô hình gốc](https://github.com/AuboRobot/aubo_description/tree/47fa5e02fa873f27f7e812d31f31e3f4cf5e56b1) · [Script tải](../scripts/fetch_description.py) · [Checksum](../scripts/robot_description_checksums.json)
- Môi trường học dùng Gymnasium. Thuật toán PPO và thao tác lưu/nạp policy sử dụng Stable-Baselines3. Mã của dự án xác định quan sát, hành động, reward, các pha và cách dùng đầu ra policy. https://gymnasium.farama.org/ · https://stable-baselines3.readthedocs.io/
- Điều khiển mô phỏng dùng ROS 2 Jazzy, ros2_control, JointTrajectoryController và Gazebo. https://docs.ros.org/en/jazzy/ · https://control.ros.org/jazzy/ · https://gazebosim.org/
- Kết quả đánh giá thuộc miền mô phỏng và cấu hình được ghi trong manifest. Triển khai phần cứng cần hiệu chuẩn TCP/cảm biến, thẩm định độ trễ và kiểm khả năng giữ vật của dụng cụ thực.

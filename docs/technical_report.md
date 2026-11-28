# Điều khiển AUBO i10 gắp và đặt hộp bằng học tăng cường PPO

**Nguyễn Ngọc Tuấn Anh · 202513045**  
**Dự án** `auboi10_rl` · **Nền tảng** ROS 2 Jazzy và Gazebo Harmonic

## 1. Bài toán và kiến trúc điều khiển

Tay máy AUBO i10 sáu khớp gắp một hộp cạnh 40 mm, chuyển hộp sang vị trí đích trên bàn, nhả hộp và rút tay. Tác vụ chạy trong Gazebo với ROS 2 và `ros2_control`. Đầu hút được mô hình hóa bằng liên kết có điều kiện. Khi đầu công tác (TCP) gần mặt trên của hộp, đúng hướng và các khớp đã dừng, adapter cho phép gắn hộp. Sau lệnh nhả, Gazebo tiếp tục tính chuyển động tự do của hộp.

**Tiêu chí thành công.** Robot phải hoàn thành pha rút tay với đầu hút đã nhả. Trong ít nhất 0,5 s, tâm hộp phải lệch đích dưới 10 mm theo mặt phẳng XY và dưới 5 mm theo Z, tốc độ ước lượng dưới 0,02 m/s và độ nghiêng dưới 5°. Điều kiện giữ ổn định giúp loại trường hợp hộp chỉ lướt qua đích.

**Phân công điều khiển.** Đầu mỗi pha, PPO hiệu chỉnh một mục tiêu có sẵn và thời lượng chuyển động. Máy trạng thái chọn chặng kế tiếp. Bộ lập quỹ đạo giải động học nghịch để tìm góc khớp tại waypoint, sau đó dùng đa thức bậc năm để nối các điểm. Bộ điều khiển nhận quỹ đạo sáu khớp và node kiểm phản hồi trong khi thực thi. Cách tổ chức này cho phép so sánh hai policy học được với một baseline dùng cùng bộ lập quỹ đạo.

## 2. Thiết kế MDP

**Một lượt và một bước.** Trạng thái mô phỏng gồm cấu hình và vận tốc robot, trạng thái của hộp, trạng thái gắn vật, đích và pha hiện tại. Khi reset, môi trường đặt robot về tư thế ban đầu và tạo kịch bản theo seed. Mỗi bước Gymnasium thực hiện một trong sáu pha **APPROACH → GRASP → LIFT → TRANSFER → PLACE → RETREAT**. Sau hành động, Gazebo cập nhật trạng thái vật lý và môi trường tính reward. Nếu pha hoàn thành, máy trạng thái chuyển tiếp. Lỗi thực thi hoặc hoàn thành pha cuối sẽ kết thúc lượt. PPO dùng hệ số chiết khấu γ = 0,98 cho mỗi bước ra quyết định.

**Quan sát.** Policy nhận 34 số. Góc khớp và vận tốc khớp chiếm 12 số. Vị trí hộp, vị trí đích và vector từ hộp tới đích chiếm 9 số. Sáu cờ biểu diễn pha, một cờ báo đã gắn vật và ba số lưu hành động trước. Ba số cuối là tuổi mẫu, cờ đã nâng và hằng số 1. Góc chia cho π, vận tốc chia cho 0,25 rad/s, tuổi mẫu chia cho 0,25 s. Dữ liệu cảm biến có thể bị trễ hoặc nhiễu. Vì vậy policy quan sát một phần trạng thái vật lý tại thời điểm ra quyết định.

**Hành động.** Ba giá trị liên tục thuộc [−1, 1]. Hai giá trị đầu dịch mục tiêu tối đa ±1 mm theo X và Y ở các pha tiếp cận, chuyển và đặt. Độ cao nâng, hạ do waypoint quy định. Giá trị thứ ba đặt hệ số thời lượng bằng 1,5 + 0,5 × a₃. Ví dụ một chặng gốc 2 s sẽ có thời lượng lệnh 2, 3 hoặc 4 s khi a₃ lần lượt bằng −1, 0 hoặc 1. Baseline dùng hành động cố định [0, 0, −1].

## 3. Phần thưởng, huấn luyện và Sim2Real

**Điểm của một pha.** Gọi Δd là khoảng cách đến mục tiêu pha trước khi thực hiện trừ khoảng cách sau khi thực hiện, tính bằng mét. Với pha chuyển hộp, khoảng cách được đo theo XY giữa hộp và đích. Với pha đặt, khoảng cách được đo trong không gian ba chiều. Mỗi pha nhận tổng điểm sau.

| Thành phần | Giá trị và ý nghĩa |
|---|---|
| Tiến độ và thời gian | +10 × Δd và −0,1 × số giây mô phỏng của pha. |
| Jerk của lệnh | −2 × chi phí jerk. Chi phí lấy trung bình bình phương jerk tham chiếu đã chia cho 2 rad/s³ trên sáu khớp, rồi lấy trung bình có trọng số thời gian trong từng chặng. |
| Gần giới hạn khớp | −2 × chi phí gần biên. Khi một khớp cách giới hạn gần nhất dưới 0,30 rad, phần thiếu so với 0,30 rad được chuẩn hóa rồi bình phương. |
| Hành động | −0,05 × trung bình bình phương ba thành phần hành động. |
| Sự kiện và lỗi | Gắp được +2, nâng đủ 0,10 m +3, hoàn thành rút tay và đặt ổn định +20. Lỗi thực thi −20 và mất thưởng sự kiện của pha đó. |

Bình phương làm chi phí tăng nhanh theo mức vi phạm. Chẳng hạn, với cùng thời lượng và các khớp khác giữ nguyên, tăng gấp đôi jerk của một khớp làm phần đóng góp của khớp đó tăng bốn lần. Bộ lập quỹ đạo và các kiểm tra khi thực thi tiếp tục giới hạn chuyển động kể cả khi policy chọn hành động bất lợi. [Hàm thưởng](../aubo_course/reward.py)

**Huấn luyện.** Dự án dùng Stable-Baselines3 PPO với policy MLP, hai lớp ẩn 64 nút, learning rate 0,0003 và batch size 64. Mỗi phiên được báo cáo dùng 256 bước tương tác theo pha. PPO nominal học với tham số danh định. PPO DR học với các tham số dưới đây. Khi đánh giá, cả hai dùng checkpoint cố định và chọn hành động ở chế độ xác định. [Cấu hình PPO](../config/train.yaml)

| Nguồn sai khác với thực tế | Cách đưa vào môi trường huấn luyện DR |
|---|---|
| Phản hồi cảm biến | Nhiễu Gaussian có độ lệch chuẩn 0,001 rad cho góc, 0,002 rad/s cho vận tốc và 0,0007 m cho vị trí hộp. |
| Trễ cảm biến | Mỗi lượt lấy một độ trễ từ 0 đến 80 ms. Bộ đệm chỉ cấp mẫu khi đến thời điểm tương ứng. |
| Động lực học | Khối lượng hộp lấy từ 0,08 đến 0,18 kg. Mômen quán tính được cập nhật theo khối lượng. Hai hệ số ma sát tiếp tuyến của hộp dùng cùng giá trị lấy từ 0,4 đến 1,0. |
| Vị trí ban đầu và đích | Mỗi tọa độ X, Y của điểm gắp và điểm đặt được dịch ngẫu nhiên trong khoảng ±5 mm quanh vị trí danh định. |

Nhiễu và trễ làm thay đổi thông tin policy nhận được. Khối lượng và ma sát thay đổi trực tiếp trong mô hình vật lý của lượt chạy. Biên dịch chuyển ±5 mm cũng xác định phạm vi vị trí đã khảo sát. [Sinh kịch bản](../aubo_course/domain.py) · [Tạo quan sát](../aubo_course/observation.py)

## 4. Triển khai trên ROS 2 và chọn checkpoint

**Giao tiếp ROS 2.** Node policy nạp checkpoint PPO DR và suy luận một lần ở đầu mỗi pha, độc lập với vòng lặp Gymnasium. Adapter nối Gazebo với các topic của dự án. Node hỗ trợ đồng hồ hệ thống và tắt nhiễu, trễ giả lập khi dùng đồng hồ này. Khi thay mô phỏng bằng phần cứng, phía cảm biến và đầu gắp cần cung cấp cùng kiểu thông điệp, hệ tọa độ, đơn vị và dấu thời gian.

| Hướng nhìn từ node policy | Topic và kiểu thông điệp |
|---|---|
| Nhận trạng thái sáu khớp | `/joint_states` · `sensor_msgs/JointState` |
| Nhận pose hộp, TCP và đích | `/perception/object_pose`, `/perception/tcp_pose`, `/task/goal_pose` · `geometry_msgs/PoseStamped` |
| Gửi quỹ đạo | `/arm_controller/joint_trajectory` · `trajectory_msgs/JointTrajectory` |
| Gửi lệnh và nhận xác nhận đầu gắp | `/gripper/command`, `/gripper/attached` · `std_msgs/Bool` |

**Thời gian và kiểm lỗi.** Với 30 phép đo `predict` trong các lượt demo thành công, trung vị là **0,58 ms**, phân vị 95 là **1,67 ms**, lớn nhất là **4,90 ms**. Trên 25 pha có phát quỹ đạo, thời gian từ lúc node bắt đầu xử lý quan sát đến khi phát lệnh quỹ đạo đầu tiên có trung vị 51,32 ms, p95 121,55 ms và lớn nhất 154,68 ms. Khoảng này kết thúc ở phía phát lệnh, trước khi controller thực thi. Ở seed 5000, tám lỗi chủ động đều dẫn đến dừng. Ví dụ, lệnh gắp khi đầu hút cách hộp 210 mm bị từ chối; khi ngắt phản hồi khớp, watchdog dừng ở tuổi dữ liệu ROS 0,251 s. [Thời gian suy luận](../evidence/timing_summary.txt) · [Kết quả kiểm lỗi](../evidence/ros_checks.json)

**Validation.** Mỗi phương pháp chạy một lượt trên mỗi seed từ 5000 đến 5019. Baseline thành công **20/20 (100%)**, PPO nominal **19/20 (95%)** và PPO DR **19/20 (95%)**. Baseline đạt tỷ lệ cao nhất trên tập này. Hai checkpoint PPO bằng nhau về số lượt thành công. PPO DR được chọn cho demo vì đã được huấn luyện với điều kiện biến thiên. [Kết quả validation](../evidence/validation.json)

**Quy trình kiểm tra.** Sau khi chọn PPO DR, ba phương pháp được đánh giá ở chế độ `randomized` trên 30 seed mới (10000–10029). Trong từng seed, bản ghi xác nhận cả ba nhận cùng tham số môi trường và cùng seed cảm biến. Mỗi cặp phương pháp–seed có một JSON kết quả cuối. Một số lần chạy từng gián đoạn trước khi lưu JSON; tỷ lệ dưới đây đánh giá 90 kết quả đã lưu và không đo độ ổn định của toàn bộ quá trình chạy theo lô. [Dữ liệu test gốc](../evidence/ket_qua_30_seed.zip)

## 5. Kết quả trên 30 seed mới

| Phương pháp | Thành công | Tỷ lệ (Wilson 95%) | Sai số XY (mm) | Thời gian (s) |
|---|---:|---:|---:|---:|
| Baseline | 29/30 | 96,7% (83,3–99,4%) | 0,856 | 137,36 |
| PPO nominal | 28/30 | 93,3% (78,7–98,2%) | 0,940 | 185,73 |
| PPO DR | 30/30 | 100% (88,6–100%) | 0,791 | 187,19 |

Tỷ lệ dùng toàn bộ 30 lượt của từng phương pháp. Hai cột cuối lấy trung bình trên các lượt thành công. Sai số XY là khoảng cách ngang giữa tâm hộp và đích sau khi đặt; thời gian là tổng thời gian thực thi các pha theo đồng hồ mô phỏng. [Bảng tổng hợp](../results/held_out_summary.csv)

**Ba lượt thất bại tập trung ở hai seed.** Ở seed 10006, baseline và PPO nominal cùng dừng ở GRASP vì đầu hút từ chối gắn. Thông báo gộp ba điều kiện khoảng cách, hướng và chuyển động nên chưa xác định được điều kiện nào lệch. Ở seed 10014, PPO nominal dừng khi đang APPROACH với lỗi `Pose cũ: base_link`. PPO DR hoàn thành cả hai seed. [Kết quả từng lượt](../results/held_out_episodes.csv)

![Chi phí jerk của lệnh theo pha trên 28 seed thành công chung](figures/held_out_phase_jerk.png)

**Hình 1.** Trung bình `jerk_cost` theo pha trên **28 seed cả ba phương pháp cùng hoàn thành**. Lấy tổng chi phí sáu pha trong mỗi lượt rồi lấy trung bình trên 28 lượt, kết quả là 0,003499 cho baseline, 0,000342 cho PPO nominal và 0,000323 cho PPO DR. Trên cùng 28 seed, PPO DR giảm khoảng **90,8% chi phí jerk của lệnh** so với baseline, đồng thời tăng thời gian từ 137,36 lên 187,19 s (**+36,3%**). Các giá trị `limit_cost` đều bằng 0 trong những pha đã ghi. [Số liệu theo pha](../results/paired_phase_cost.csv)

## 6. Chuyển động đo được và kết luận

![Vận tốc lệnh và phản hồi, gia tốc lệnh và gia tốc ước lượng của khớp cẳng tay](figures/baseline_forearm_motion.png)

**Hình 2.** Baseline, seed 0, chặng tiếp cận đầu tiên (`above_pick_1`), khớp cẳng tay `foreArm_joint`. Vận tốc phản hồi lấy từ Gazebo. Gia tốc phản hồi được ước lượng bằng đạo hàm số của vận tốc theo dấu thời gian mô phỏng, chỉ trong cùng chặng. Khoảng lấy mẫu trung vị là 10 ms. Trục ngang tính từ thời điểm bắt đầu quỹ đạo lệnh. [Dữ liệu của hình](../evidence/motion/baseline_forearm.csv)

Khớp tăng tốc từ gần 0 lên **0,02387 rad/s tại 1,077 s**, sau đó giảm còn **0,00134 rad/s tại 1,997 s**. Tại 0,397 s, gia tốc ước lượng là **+0,0333 rad/s²**; tại 1,597 s là **−0,0359 rad/s²**. Phản hồi thể hiện được hai đoạn tăng tốc và hãm, nhưng gia tốc ước lượng dao động quanh đường lệnh, rõ nhất gần vùng đổi dấu. Đạo hàm theo thời gian khuếch đại biến động giữa hai mẫu vận tốc; jerk trong reward được tính từ lệnh tham chiếu. Lượt baseline này về sau dừng ở `transfer_13`: sai số khớp vai còn 0,02603 rad so với ngưỡng 0,005 rad. Hình minh họa một chặng đã thực hiện; tỷ lệ thành công được đánh giá riêng trên cả lượt.

**Kết luận thực nghiệm.** PPO DR phù hợp cho demo vì hoàn thành 30/30 lượt, đạt sai số XY trung bình 0,791 mm và có chi phí jerk lệnh thấp hơn baseline. Baseline hoàn thành nhanh nhất. Chênh lệch thành công giữa PPO DR, baseline và PPO nominal chỉ là một đến hai lượt trên 30 seed. Dữ liệu ủng hộ lựa chọn checkpoint cho miền đã kiểm; cần thêm seed và nhiều lần huấn luyện độc lập để đánh giá riêng tác dụng của DR.

**Giới hạn Sim2Real.** Bộ test lưu chi phí jerk lệnh theo pha; phép đo vận tốc và gia tốc ở Hình 2 lấy từ một log baseline riêng. Các phép đo hiện có chưa xác lập mức rung cơ khí trên robot thật hay hạn chót thời gian thực của toàn hệ thống. Khi chuyển sang phần cứng, cần đối chiếu TCP và hệ tọa độ, đo trễ cảm biến–controller, rồi kiểm khả năng giữ hộp của giác hút theo tải. Liên kết lý tưởng trong Gazebo chưa mô tả rò khí hoặc mất lực hút.

**Điều kiện tái lập.** Ubuntu 24.04 trên WSL 2, ROS 2 Jazzy, Gazebo Harmonic, Python 3.12.3, Gymnasium 1.1.1 và Stable-Baselines3 2.6.0. Mô hình robot từ AuboRobot/aubo_description tại commit `47fa5e02fa873f27f7e812d31f31e3f4cf5e56b1`. Checkpoint demo là `runs/ppo_dr_256_a/policy.zip`; SHA-256 đối chiếu với manifest của bộ test là `7cee637d568388ca926806c227a2a6c5df85cd8ab6c8718349f2a2f727f510c2`. [Phiên bản thư viện](../evidence/environment.json) · [Nguồn mô hình](sources.md) · [Hướng dẫn chạy demo](../README.md)

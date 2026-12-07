# Tự đánh giá

## Dùng AI

| Công cụ | Dùng cho việc gì | Chỗ gợi ý chưa đúng và cách phát hiện |
|---|---|---|
| Codex (trợ lý AI trong môi trường làm việc) | Rà soát hợp đồng hàm, triển khai TODO trong CP1–CP5, đọc kết quả, soạn báo cáo tiếng Việt. | Bản đầu dùng chính các phiên bản Python đang có sẵn nên preflight báo lệch phiên bản; mình kiểm tra `ENVIRONMENT.md`, chạy `uv sync --locked`, rồi chạy lại preflight và pipeline bằng môi trường `.venv`. Các phép tính được đối chiếu với test checkpoint và số liệu JSON sinh ra. |

Kết quả tự kiểm chứng: sau khi đồng bộ môi trường, CP1–CP5 đều qua test; pipeline riêng MSHV sinh `run_status.json` trạng thái `ok`. RMS CP4 giảm từ 11.654 xuống 0.038 px và deskew giảm RMS tường từ 0.13966 xuống 0.01668 m.

## Việc tốn nhiều thời gian nhất

Lần theo thứ tự biến đổi giữa `{L}`, `{B}`, `{W}` và `{C}` rồi kiểm tra dấu của hiệu chỉnh yaw/dịch ngang. Mình xác nhận bằng cách so residual trước/sau trên log cá nhân và bảo đảm RMS giảm.

## Một điều sẽ kiểm tra ngay khi làm với robot thật

Kiểm tra đồng bộ timestamp và độ lệch giữa thời điểm đo với thời điểm nhận của camera/LiDAR; đồng thời xác nhận quy ước trục và extrinsic bằng một mốc tĩnh có vị trí đo độc lập.

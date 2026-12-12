# AGENTS.md - Quy Tắc Hoạt Động Cho AI Agent

Tài liệu này định nghĩa các quy tắc bắt buộc mà mọi AI Agent (Cursor, Copilot, Windsurf, Cline, v.v.) **phải tuân thủ tuyệt đối** khi hỗ trợ lập trình trong dự án này.

## 1. Bối Cảnh Dự Án
- Đây là **dự án làm việc nhóm gồm 4 thành viên**, được phân chia rõ ràng theo từng module/file riêng biệt.
- Cấu trúc dự án, khung code (skeleton) và chữ ký hàm (function signatures) của các module khác **đã được định nghĩa sẵn**.
- Mọi sự thay đổi ngoài phạm vi file hiện tại đều có nguy cơ gây xung đột code (merge conflict) hoặc phá vỡ logic của thành viên khác.

## 2. Quy Tắc Cốt Lõi (BẮT BUỘC)

### 2.1. Giới Hạn Phạm Vi Chỉnh Sửa (Strict File Scope)
- **CHỈ ĐƯỢC PHÉP** chỉnh sửa, thêm hoặc xóa code trong **duy nhất file mà người dùng đang mở/thao tác** (hoặc file được người dùng chỉ định rõ ràng trong prompt).
- **TUYỆT ĐỐI KHÔNG** tự ý tạo file mới, đổi tên file, hoặc chỉnh sửa bất kỳ file nào thuộc module của thành viên khác.

### 2.2. Tương Tác Với Các Module Khác (Read-Only)
- Bạn **ĐƯỢC PHÉP ĐỌC** các file khác trong dự án để hiểu rõ tham số đầu vào, kiểu dữ liệu trả về và mục đích của các hàm có sẵn.
- Khi cần sử dụng tính năng từ module khác, **CHỈ ĐƯỢC GỌI HÀM (Call Function)** dựa trên tên hàm và khung code đã có.
- **NGHIÊM CẤM** viết thêm logic, sửa đổi nội dung, hoặc tự ý implement hộ các hàm đang để trống (`TODO` / `pass` / khung rỗng) ở các file khác.

### 2.3. Quy Tắc Thông Báo & Xác Nhận
- Trước hoặc ngay sau khi thực hiện thay đổi, Agent **BẮT BUỘC PHẢI THÔNG BÁO RÕ RÀNG** cho người dùng biết:
  1. Tên file duy nhất đang được chỉnh sửa.
  2. Xác nhận rằng không có file nào của thành viên khác bị tác động.
  3. Liệt kê các hàm từ module khác đã được gọi (nếu có) và cảnh báo nếu hàm đó hiện mới chỉ có khung code (chưa có logic xử lý bên trong) để người dùng nắm thông tin.

## 3. Mẫu Phản Hồi Bắt Buộc Khi Sửa Code
Mỗi khi hoàn thành một tác vụ viết/sửa code, Agent phải đính kèm thông báo theo định dạng sau:

> **📢 Thông báo phạm vi tác động:**
> - **File đã chỉnh sửa:** `[Tên_file_của_bạn]`
> - **Trạng thái các module khác:** Giữ nguyên (Không chỉnh sửa).
> - **Hàm liên kết đã gọi:** `[Tên_hàm_từ_module_khác]` *(Lưu ý: Chỉ gọi theo khung có sẵn, chưa can thiệp vào nội dung hàm)*.

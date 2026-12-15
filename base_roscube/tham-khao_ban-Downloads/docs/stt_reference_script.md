# STT ground-truth script — Kịch bản 8 (Conversation)

Đây là **câu tham chiếu (ground-truth)** để tính WER/CER cho STT.

**Cách đọc khi thu Bag A (`bag8_conv_script`):**
- Đọc **lần lượt từ câu 1 → 25**, **đọc đúng từng chữ** như viết ở đây.
- **Mỗi câu là một lượt**: đọc xong 1 câu thì **đợi robot trả lời xong + ~2 giây**
  (STT bị tắt mic khi robot đang nói, tự bật lại 1.5 s sau khi robot nói xong)
  rồi mới đọc câu tiếp theo.
- Giữ đúng thứ tự — script phân tích khớp câu nhận được với câu tham chiếu **theo thứ tự**.
- Nếu lỡ đọc sai/lặp một câu, cứ đọc lại đúng câu đó rồi đi tiếp, và **ghi chú lại số câu**
  để tôi căn chỉnh (hoặc bỏ câu đó khỏi thống kê).
- Đọc giọng tự nhiên, tốc độ bình thường, đúng khoảng cách mic như lúc vận hành thật.

> Câu 1 và 25 là câu chào/tạm biệt (robot chặn, không gọi LLM) — vẫn tính WER bình thường.
> Các câu còn lại là câu hỏi thông tin để robot trả lời (dùng cho cả latency + chất lượng LLM).
> **Không có câu "dẫn tôi đến phòng X"** ở đây để robot không tự chạy đi — phần đó nằm ở Bag B.

| # | Câu đọc (ground-truth) |
|---|---|
| 1 | Xin chào. |
| 2 | Bạn tên là gì. |
| 3 | Bạn là robot gì vậy. |
| 4 | Bạn đang làm việc ở đâu. |
| 5 | Đây là tầng mấy của tòa nhà. |
| 6 | Tòa nhà này là tòa nhà nào. |
| 7 | Viện Hàn lâm Khoa học và Công nghệ Việt Nam là cơ quan gì. |
| 8 | Tầng này có những phòng nghiên cứu nào. |
| 9 | Phòng nghiên cứu của Robot nằm ở đâu. |
| 10 | Phòng PLC là phòng gì. |
| 11 | Phòng của tiến sĩ Ngô Mạnh Tiến ở đâu. |
| 12 | Ở tầng này có nhà vệ sinh không. |
| 13 | Bạn có thể giúp tôi việc gì. |
| 14 | Bạn có thể dẫn đường cho khách hàng không. |
| 15 | Nhóm nghiên cứu ở đây làm về lĩnh vực gì. |
| 16 | Robot lễ tân như bạn hoạt động thế nào. |
| 17 | Hôm nay tôi muốn tìm hiểu về phòng tự động hóa. |
| 18 | Bạn nói được mấy thứ tiếng. |
| 19 | Bạn có thể trò chuyện bằng tiếng Việt không. |
| 20 | Cho tôi hỏi thêm về Viện Vật lý. |
| 21 | Tôi là khách đến tham quan phòng nghiên cứu. |
| 22 | Bạn thấy hôm nay thế nào. |
| 23 | Cảm ơn bạn đã giúp đỡ. |
| 24 | Rất vui được nói chuyện với bạn. |
| 25 | Tạm biệt. |

---

Phiên bản thuần văn bản (một câu mỗi dòng) để script đọc tự động nếu cần —
giữ **đúng thứ tự và số dòng** như bảng trên:

```
Xin chào.
Bạn tên là gì.
Bạn là robot gì vậy.
Bạn đang làm việc ở đâu.
Đây là tầng mấy của tòa nhà.
Tòa nhà này là tòa nhà nào.
Viện Hàn lâm Khoa học và Công nghệ Việt Nam là cơ quan gì.
Tầng này có những phòng nghiên cứu nào.
Phòng nghiên cứu Robot nằm ở đâu.
Phòng PLC là phòng gì.
Phòng của tiến sĩ Ngô Mạnh Tiến ở đâu.
Ở tầng này có nhà vệ sinh không.
Bạn có thể giúp tôi việc gì.
Bạn có thể dẫn đường cho khách không.
Nhóm nghiên cứu ở đây làm về lĩnh vực gì.
Robot lễ tân như bạn hoạt động thế nào.
Hôm nay tôi muốn tìm hiểu về phòng tự động hóa.
Bạn nói được mấy thứ tiếng.
Bạn có thể trò chuyện bằng tiếng Việt không.
Cho tôi hỏi thêm về Viện Vật lý.
Tôi là khách đến tham quan phòng nghiên cứu.
Bạn thấy hôm nay thế nào.
Cảm ơn bạn đã giúp đỡ.
Rất vui được nói chuyện với bạn.
Tạm biệt.
```

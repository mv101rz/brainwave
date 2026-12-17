# restart_configure – كود مشروع BRAINWAVE

| الملف | وظيفته |
|---|---|
| `arduino/ball_sorter/ball_sorter.ino` | كود الأردوينو (تفتحه في Arduino IDE) |
| `arduino/ball_sorter.hex` | نفس الكود متجمّع، الباي بيرفعه على الأردوينو |
| `pi/ball_sorter.py` | البرنامج الأساسي على الباي |
| `pi/ball_mask.py` | بيحدد حدود الكورة ولونها (OpenCV) |
| `pi/web_view.py` | صفحة الكاميرا والعداد: `http://MVRZ.local:8080` |
| `pi/models/ball_cls.onnx` | موديل YOLOv8 اللي دربناه على الكور |
| `pi/models/yolov8n.onnx` | YOLO العادي، احتياطي لو ملف الموديل بتاعنا ضاع |
| `pi/ball_sorter.service` | التشغيل التلقائي أول ما الباي ياخد كهربا |
| `pi/flash_uno.py` , `pi/install.sh` , `deploy.ps1` | الرفع |

## الرفع (الباي شغال، وعلى نفس الواي فاي، والأردوينو والكاميرا متوصلين بيه)

```powershell
powershell -ExecutionPolicy Bypass -File E:\restart_configure\deploy.ps1
```

## خطوات الورق ومكانها في الكود

| الخطوة | المكان |
|---|---|
| 1-2 كهربا ثم تشغيل تلقائي | `ball_sorter.service` |
| 3 السير 5 سم/ث | `startConveyor()` بعد `START` من `serve()` |
| 4-5 الـIR ثم `T,num` | `checkIR()` , `newBall()` |
| 6-7 الكاميرا واللون | `watch_ball()` , `decide()` |
| 8 `C,num,door,name` | `handle_ball()` |
| 9 المسافة ÷ السرعة ثم السيرفو | `applyDecision()` , `updateBallsAndServos()` |
| 10 العد والشاشة | `lcdCounters()` |
| 11 غير معروف | `countUndefined()` |

المسافات: IR للكاميرا 6، للسيرفو 1 = 7، للسيرفو 2 = 30، للسيرفو 3 = 52، السير 80 سم.
لو غيّرت مسافة، غيّرها في الملفين: `ball_sorter.ino` و `ball_sorter.py`.

زوايا السيرفوهات: مقفول `90, 55, 90` ومفتوح `45, 120, 35`.

## أوامر مفيدة على الباي

```bash
journalctl -u ball_sorter -f                       # اللوج المباشر
sudo systemctl stop ball_sorter                    # إيقاف
python3 ~/restart_configure/pi/ball_sorter.py --test-servos   # تجربة السيرفوهات (بعد الإيقاف)
sudo systemctl start ball_sorter                   # تشغيل
```

الرجوع للكود القديم:
```bash
sudo cp ~/ball_sorter.service.old /etc/systemd/system/ball_sorter.service && sudo systemctl daemon-reload && sudo systemctl restart ball_sorter
```

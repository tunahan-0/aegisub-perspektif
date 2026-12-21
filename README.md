# Aegisub Perspektif Hesaplayıcı

Videodaki eğik bir yüzeyin (tabela, kağıt, ekran vb.) dört köşesini girin, yazınızı o yüzeye oturtan Aegisub etiketlerini alın (`\pos`, `\frx`, `\fry`, `\frz`, `\fscx`, `\fscy`, `\fax` ve gerekirse `\org`).

## Kurulum

### Hazır program (önerilen)

**Releases** sekmesinden `.exe` dosyasını indirip çalıştırın. Kurulum gerekmez.

### Python ile

Bilgisayarınızda Python kurulu olmalıdır. Proje klasöründe:

```
pip install -r requirements.txt
python aegisub_perspective.py
```

## Kullanım

1. **Köşeleri okuyun.** Aegisub'da videoyu açın, fareyi yüzeyin köşelerine götürüp koordinatları not edin.
2. **Köşeleri girin.** Sırası saat yönündedir: sol üst, sağ üst, sağ alt, sol alt.
3. **Yazı bilgilerini girin.** Satırınızda (ya da stilinizde) ne varsa aynısını yazın:
   - **Metin:** Yalnızca ekranda görünen yazı, etiketsiz ve tek satır.
   - **Font:** `\fn` ile yazdığınız adın veya stilin kullandığı font isminin aynısı (örneğin `Comic Sans MS`).
   - **Boyut:** `\fs` değeri, veya stildeki yazı boyutu değeri.
   - **Kalın:** Yazı kalınsa işaretleyin.
4. **Video çözünürlüğünü girin.** Script çözünürlüğü (PlayRes), örneğin `1920x1080`.
5. **HESAPLA**'ya basın, alttaki etiket satırını kopyalayıp Aegisub'daki satırınıza yapıştırın.

### Ayarlar

| Ayar | Ne işe yarar |
|---|---|
| Yerleşim: **Sığdır** | Yazının tamamı, köşeleri verilmiş yüzeyin içine sığar. |
| Yerleşim: **Genişliğe** | Yazı, köşeleri verilmiş yüzeyin genişliğini kaplar. |
| Yerleşim: **Yüksekliğe** | Yazı, köşeleri verilmiş yüzeyin yüksekliğini kaplar. |
| **Ölçek ×** | Yazıyı köşeleri verilmiş alan içerisinde büyütür ya da küçültür. `1` tam boy, `0.8` yüzde 80. |
| **Hizalama (`\an`)** | Yazının yüzeyde nereye sabitleneceği. `5` ortadır. |
| **`\fax = 0`** | Aynı görüntüyü `\fax` kullanmadan, `\org` ile verir. Varsayılan sonucu beğenmezseniz deneyin. |

"Yazıyı ölçüp yüzeye bozmadan sığdır" kutusunu kapatırsanız yazı bilgisi gerekmez; etiketler yazı kutusu yüzeyin tamamıymış gibi hesaplanır. Yazı ölçümü yalnızca Windows'ta çalışır.

## Dikkat edilmesi gerekenler

- Satırın `\fs` değeri programa girdiğinizle aynı olmalı.
- Stilin `ScaleX` ve `ScaleY` değerleri 100 olmalı.
- Yeni etiketleri yapıştırırken satırdaki eski `\an`, `\pos`, `\org`, `\frx`, `\fry`, `\frz`, `\fscx`, `\fscy` ve `\fax` etiketlerini silin.
- Yüzeyin gerçek en-boy oranı köşelerden **tahmin edilir**. Köşeleri dikkatli ölçün.
- Kırmızı bir uyarı çıkarsa okuyun; tahmin güvenilir değilse hangi etiketi elle düzeltmeniz gerektiğini söyler.

## Komut satırı (isteğe bağlı)

```
python aegisub_perspective.py "x1,y1,x2,y2,x3,y3,x4,y4" --res 1920x1080 --text "Yazı" --font Arial --fontsize 60
```

Tüm seçenekler için: `python aegisub_perspective.py --help`

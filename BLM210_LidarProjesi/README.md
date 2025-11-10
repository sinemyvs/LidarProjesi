# BLM210 - Lidar Verileri ile Hassas Yanaşma ve Geometrik Hesaplamalar

Bu proje, BLM210 Programlama Laboratuvarı I dersi kapsamında geliştirilmiştir. Proje, bir `.toml` formatındaki Lidar verisini okur, veriyi filtreler, Kartezyen koordinatlara dönüştürür, RANSAC algoritması ile nokta bulutu içerisinden doğruları tespit eder, bu doğruların kesişim ve açı analizini yapar ve son olarak tüm bu süreci SFML kütüphanesi kullanarak grafiksel olarak görselleştirir.

## Özellikler

- **TOML Parser:** Harici kütüphane kullanmadan `.toml` formatındaki Lidar verilerini okur.
- **Veri İşleme:** Lidar menzil verilerini filtreler ve kutupsal koordinatlardan Kartezyen (x,y) koordinatlara dönüştürür.
- **RANSAC Algoritması:** Gürültülü nokta bulutu içerisinden doğrusal hatları tespit eder.
- **Geometrik Analiz:** Tespit edilen doğrular arasındaki kesişim noktalarını ve açıları hesaplar.
- **Filtreleme:** Sadece aralarındaki açı 60 dereceden büyük olan doğru çiftlerini seçer.
- **Görselleştirme:** SFML kullanarak tüm nokta bulutunu, tespit edilen doğruları, robotun konumunu ve anlamlı kesişim noktalarını grafiksel bir arayüzde gösterir.

## Gereksinimler

1.  **C++ Derleyicisi:** `g++` (MinGW-w64 ile Windows'a kurulabilir).
2.  **Visual Studio Code:** Kod editörü ve IDE.
3.  **VS Code Eklentileri:**
    -   C/C++
    -   C/C++ Extension Pack
4.  **SFML Kütüphanesi:** 2.6.x veya uyumlu bir sürüm.
    -   [SFML İndirme Sayfası](https://www.sfml-dev.org/download.php)

## Kurulum ve Derleme (Visual Studio Code)

1.  **SFML'yi İndirin ve Kurun:**
    -   SFML'yi bilgisayarınızda bir dizine (örneğin `C:/sfml/`) çıkarın.
    -   **ÖNEMLİ:** SFML'nin `bin` klasörünü (örneğin `C:/sfml/bin`) sisteminizin PATH çevre değişkenine ekleyin. Bu, program çalıştığında `.dll` dosyalarının bulunabilmesi için gereklidir.

2.  **Projeyi Klonlayın veya İndirin:**
    -   Bu projenin dosyalarını bir klasöre yerleştirin (örneğin `D:/Projeler/BLM210_LidarProjesi/`).

3.  **VS Code Ayarlarını Güncelleyin:**
    -   `.vscode/tasks.json` dosyasını açın.
    -   `-I"C:/sfml/include"` ve `-L"C:/sfml/lib"` satırlarındaki `C:/sfml/` yolunu, kendi SFML kurulum yolunuzla değiştirin.

4.  **Projeyi Derleyin:**
    -   VS Code'da projeyi açın (`File -> Open Folder`).
    -   Terminali açın ve `Terminal -> Run Build Task...` menüsünü seçin veya `Ctrl+Shift+B` kısayolunu kullanın.
    -   `C/C++: g++.exe build active file` seçeneğini seçin.
    -   Derleme başarılı olursa, klasörünüzde bir `main.exe` dosyası oluşacaktır.

5.  **Projeyi Çalıştırın ve Hata Ayıklayın:**
    -   `main.cpp` dosyası açıkken `F5` tuşuna basın. Program çalışacak ve SFML penceresi açılacaktır.

## Klasör Yapısı

```
BLM210_LidarProjesi/
├── .vscode/
│   ├── launch.json       # Hata ayıklama yapılandırması
│   └── tasks.json        # Derleme görevi yapılandırması
├── main.cpp              # Ana C++ kaynak kodu
├── lidar1.toml           # Örnek Lidar veri dosyası
├── arial.ttf             # SFML için gerekli font dosyası
└── README.md             # Bu dosya
```

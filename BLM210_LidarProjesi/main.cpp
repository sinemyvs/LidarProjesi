#define _USE_MATH_DEFINES
#include <iostream>
#include <vector>
#include <string>
#include <fstream>
#include <sstream>
#include <algorithm>
#include <cmath>
#include <ctime>
#include <cstdlib>
#include <SFML/Graphics.hpp>

// --- 1. VERİ YAPILARI ---

struct Point2D
{
    double x = 0.0;
    double y = 0.0;
};

struct Line
{
    double a = 0.0, b = 0.0, c = 0.0;
    std::vector<Point2D> inliers;
};

struct LidarData
{
    double angle_min = 0.0, angle_max = 0.0, angle_increment = 0.0;
    double range_min = 0.0, range_max = 0.0;
    std::vector<double> ranges;
};

struct IntersectionInfo
{
    Point2D intersectionPoint;
    double angleDegrees;
    double distanceFromOrigin;
};

// --- 2. YARDIMCI FONKSİYONLAR ---

void trim(std::string &s)
{
    s.erase(s.begin(), std::find_if(s.begin(), s.end(), [](unsigned char ch)
                                    { return !std::isspace(ch); }));
    s.erase(std::find_if(s.rbegin(), s.rend(), [](unsigned char ch)
                         { return !std::isspace(ch); })
                .base(),
            s.end());
}

double pointToLineDistance(const Point2D &point, const Line &line)
{
    double denominator = std::sqrt(line.a * line.a + line.b * line.b);
    if (std::abs(denominator) < 1e-9)
        return 0.0;
    return std::abs(line.a * point.x + line.b * point.y + line.c) / denominator;
}

// --- 3. ANA MANTIK FONKSİYONLARI ---

LidarData parseTomlFile(const std::string &filename)
{
    LidarData data;
    std::ifstream file(filename);
    if (!file.is_open())
        throw std::runtime_error("Dosya acilamadi: " + filename);

    std::string line;
    bool is_reading_ranges = false;

    while (std::getline(file, line))
    {
        trim(line);
        if (line.empty() || line[0] == '[')
            continue;

        if (is_reading_ranges)
        {
            if (line.find(']') != std::string::npos)
            {
                is_reading_ranges = false;
                line = line.substr(0, line.find(']'));
            }
            std::stringstream ss(line);
            std::string range_str;
            while (std::getline(ss, range_str, ','))
            {
                trim(range_str);
                if (!range_str.empty())
                {
                    try
                    {
                        data.ranges.push_back(std::stod(range_str));
                    }
                    catch (...)
                    {
                    }
                }
            }
        }
        else
        {
            size_t eq_pos = line.find('=');
            if (eq_pos != std::string::npos)
            {
                std::string key = line.substr(0, eq_pos);
                std::string value = line.substr(eq_pos + 1);
                trim(key);
                trim(value);

                try
                {
                    if (key == "angle_min")
                        data.angle_min = std::stod(value);
                    else if (key == "angle_max")
                        data.angle_max = std::stod(value);
                    else if (key == "angle_increment")
                        data.angle_increment = std::stod(value);
                    else if (key == "range_min")
                        data.range_min = std::stod(value);
                    else if (key == "range_max")
                        data.range_max = std::stod(value);
                    else if (key == "ranges")
                    {
                        is_reading_ranges = true;
                        value = value.substr(value.find('[') + 1);
                        if (value.find(']') != std::string::npos)
                        {
                            is_reading_ranges = false;
                            value = value.substr(0, value.find(']'));
                        }
                        std::stringstream ss(value);
                        std::string range_str;
                        while (std::getline(ss, range_str, ','))
                        {
                            trim(range_str);
                            if (!range_str.empty())
                                data.ranges.push_back(std::stod(range_str));
                        }
                    }
                }
                catch (...)
                {
                }
            }
        }
    }
    return data;
}

std::vector<Point2D> processLidarData(const LidarData &data)
{
    std::vector<Point2D> points;
    for (size_t i = 0; i < data.ranges.size(); ++i)
    {
        double range = data.ranges[i];
        if (range < data.range_min || range > data.range_max)
            continue;

        double angle = data.angle_min + i * data.angle_increment;
        Point2D p;
        p.x = range * std::cos(angle);
        p.y = range * std::sin(angle);
        points.push_back(p);
    }
    return points;
}

std::vector<Line> findAllLines(std::vector<Point2D> &points, int numLinesToFind)
{
    std::vector<Line> foundLines;
    const int RANSAC_ITERATIONS = 500;
    const double DISTANCE_THRESHOLD = 0.05; // 5 cm
    const int MIN_INLIERS_FOR_LINE = 8;

    for (int k = 0; k < numLinesToFind; ++k)
    {
        if (points.size() < MIN_INLIERS_FOR_LINE)
            break;

        Line bestLine;
        int maxInliers = 0;

        for (int i = 0; i < RANSAC_ITERATIONS; ++i)
        {
            int idx1 = rand() % points.size();
            int idx2 = rand() % points.size();
            if (idx1 == idx2)
                continue;

            Point2D p1 = points[idx1];
            Point2D p2 = points[idx2];

            Line currentLine;
            currentLine.a = p2.y - p1.y;
            currentLine.b = p1.x - p2.x;
            currentLine.c = -currentLine.a * p1.x - currentLine.b * p1.y;

            int inlierCount = 0;
            for (const auto &p : points)
            {
                if (pointToLineDistance(p, currentLine) < DISTANCE_THRESHOLD)
                    inlierCount++;
            }

            if (inlierCount > maxInliers)
            {
                maxInliers = inlierCount;
                bestLine = currentLine;
            }
        }

        if (maxInliers >= MIN_INLIERS_FOR_LINE)
        {
            std::vector<Point2D> remainingPoints;
            for (const auto &p : points)
            {
                if (pointToLineDistance(p, bestLine) < DISTANCE_THRESHOLD)
                {
                    bestLine.inliers.push_back(p);
                }
                else
                {
                    remainingPoints.push_back(p);
                }
            }
            foundLines.push_back(bestLine);
            points = remainingPoints;
        }
        else
        {
            break;
        }
    }
    return foundLines;
}

std::vector<IntersectionInfo> analyzeLines(const std::vector<Line> &lines)
{
    std::vector<IntersectionInfo> validIntersections;
    const double MIN_ANGLE_DEGREES = 60.0;

    for (size_t i = 0; i < lines.size(); ++i)
    {
        for (size_t j = i + 1; j < lines.size(); ++j)
        {
            const Line &line1 = lines[i];
            const Line &line2 = lines[j];

            double det = line1.a * line2.b - line2.a * line1.b;
            if (std::abs(det) < 1e-9)
                continue;

            Point2D intersection;
            intersection.x = (line1.b * line2.c - line2.b * line1.c) / det;
            intersection.y = (line1.c * line2.a - line2.c * line1.a) / det;

            double dot = line1.a * line2.a + line1.b * line2.b;
            double mag1 = std::sqrt(line1.a * line1.a + line1.b * line1.b);
            double mag2 = std::sqrt(line2.a * line2.a + line2.b * line2.b);
            if (mag1 < 1e-9 || mag2 < 1e-9)
                continue;

            double cosAngle = dot / (mag1 * mag2);
            cosAngle = std::max(-1.0, std::min(1.0, cosAngle)); // Clamp value for safety
            double angleRad = std::acos(cosAngle);
            double angleDeg = angleRad * 180.0 / M_PI;
            if (angleDeg > 90.0)
                angleDeg = 180.0 - angleDeg;

            if (angleDeg >= MIN_ANGLE_DEGREES)
            {
                IntersectionInfo info;
                info.intersectionPoint = intersection;
                info.angleDegrees = angleDeg;
                info.distanceFromOrigin = std::sqrt(intersection.x * intersection.x + intersection.y * intersection.y);
                validIntersections.push_back(info);
            }
        }
    }
    return validIntersections;
}

void drawProject(const std::vector<Point2D> &allPoints,
                 const std::vector<Line> &foundLines,
                 const std::vector<IntersectionInfo> &intersections)
{

    const unsigned int WINDOW_SIZE = 800;
    // SFML 3.0 Güncellemesi: Pencere boyutu { } içinde verilir
    sf::RenderWindow window(sf::VideoMode({WINDOW_SIZE, WINDOW_SIZE}), "BLM210 - Lidar Projesi");

    // Dinamik ölçekleme kısmı aynı kalabilir
    double max_coord_abs = 1.0;
    for (const auto &p : allPoints)
    {
        max_coord_abs = std::max({max_coord_abs, std::abs(p.x), std::abs(p.y)});
    }
    double scale = (WINDOW_SIZE * 0.9) / (max_coord_abs * 2.0);

    auto transform = [&](const Point2D &worldP) -> sf::Vector2f
    {
        float screenX = static_cast<float>(worldP.x * scale + WINDOW_SIZE / 2.0f);
        float screenY = static_cast<float>(-worldP.y * scale + WINDOW_SIZE / 2.0f);
        return {screenX, screenY};
    };

    sf::Font font;
    // SFML 3.0 Güncellemesi: 'loadFromFile' artık 'openFromFile' oldu
    if (!font.openFromFile("ARIAL.TTF"))
    {
        std::cerr << "Font yuklenemedi! Proje klasorunde ARIAL.TTF oldugundan emin olun." << std::endl;
        return;
    }

    std::vector<sf::Color> lineColors = {sf::Color::Green, sf::Color(0, 150, 255), sf::Color::Yellow,
                                         sf::Color::Magenta, sf::Color::Cyan, sf::Color(255, 128, 0)};

    while (window.isOpen())
    {
        // SFML 3.0 Güncellemesi: Olay (event) döngüsü tamamen değişti
        std::optional<sf::Event> event;
        while ((event = window.pollEvent()))
        {
            if (event->is<sf::Event::Closed>())
            {
                window.close();
            }
        }

        window.clear(sf::Color(20, 20, 40));

        sf::CircleShape pointShape(1.f);
        pointShape.setFillColor(sf::Color(100, 100, 120));
        for (const auto &p : allPoints)
        {
            pointShape.setPosition(transform(p));
            window.draw(pointShape);
        }

        for (size_t i = 0; i < foundLines.size(); ++i)
        {
            sf::CircleShape linePointShape(2.5f);
            linePointShape.setFillColor(lineColors[i % lineColors.size()]);
            for (const auto &p : foundLines[i].inliers)
            {
                linePointShape.setPosition(transform(p));
                window.draw(linePointShape);
            }
        }

        sf::CircleShape robotShape(6.f);
        robotShape.setFillColor(sf::Color::Red);
        // SFML 3.0 Güncellemesi: setOrigin(x, y) yerine setOrigin({x, y}) kullanılır
        robotShape.setOrigin({6.f, 6.f});
        robotShape.setPosition(transform({0, 0}));
        window.draw(robotShape);

        for (const auto &info : intersections)
        {
            sf::Vector2f screenPos = transform(info.intersectionPoint);

            sf::CircleShape intersectionShape(7.f);
            intersectionShape.setFillColor(sf::Color::Yellow);
            intersectionShape.setOutlineColor(sf::Color::Black);
            intersectionShape.setOutlineThickness(1);
            intersectionShape.setOrigin({7.f, 7.f}); // Güncelleme
            intersectionShape.setPosition(screenPos);
            window.draw(intersectionShape);

            // SFML 3.0 Güncellemesi: Vertex constructor'ı {pozisyon, renk} şeklinde kullanılır
            sf::Vertex lineToOrigin[] = {
                {{transform({0, 0})}, sf::Color::White},
                {{screenPos}, sf::Color::White}};
            // SFML 3.0 Güncellemesi: 'sf::Lines' artık 'sf::PrimitiveType::Lines' olmalı
            window.draw(lineToOrigin, 2, sf::PrimitiveType::Lines);

            std::stringstream ss;
            ss.precision(2);
            ss << std::fixed << info.angleDegrees << " derece\n"
               << info.distanceFromOrigin << "m";

            // SFML 3.0 Güncellemesi: Text constructor'ı (font, string, size) şeklinde kullanılır
            sf::Text text(font, ss.str(), 14);
            text.setFillColor(sf::Color::White);
            text.setPosition({screenPos.x + 15, screenPos.y - 15}); // Güncelleme
            window.draw(text);
        }

        window.display();
    }
}


// --- MAIN FONKSIYONU ---
int main() {
    // Rastgele sayı üretecini programın başında bir kez başlatmamız yeterli
    srand(static_cast<unsigned int>(time(0)));

    // Kullanıcının sürekli yeni dosyalar girebilmesi için ana uygulama döngüsü
    while (true) {
        std::cout << "\n----------------------------------------------------" << std::endl;
        std::cout << "Lutfen islenecek .toml dosyasinin adini girin (orn: lidar1.toml):" << std::endl;
        std::cout << "(Programdan cikmak icin 'cikis' yazip Enter'a basin)" << std::endl;
        std::cout << ">> "; // Kullanıcı girişi için imleç

        std::string filename;
        std::cin >> filename;

        // Kullanıcı çıkmak isterse döngüyü kır
        if (filename == "cikis" || filename == "CIKIS" || filename == "exit") {
            std::cout << "Programdan cikiliyor..." << std::endl;
            break; 
        }

        // Hata yönetimi: Kullanıcı geçersiz bir dosya adı girerse program çökmesin.
        try {
            std::cout << "\nAdim 1: Veri okunuyor (" << filename << ")..." << std::endl;
            LidarData lidar_data = parseTomlFile(filename);
            
            std::cout << "Adim 2: Veri isleniyor..." << std::endl;
            std::vector<Point2D> pointCloud = processLidarData(lidar_data);
            if (pointCloud.size() < 20) {
                // Yeterli nokta yoksa bu dosyayı atla ve yeni dosya sor
                throw std::runtime_error("Islem icin yeterli gecerli nokta bulunamadi. Lutfen baska bir dosya deneyin.");
            }
            
            std::cout << "Adim 3: RANSAC ile dogrular tespit ediliyor..." << std::endl;
            std::vector<Point2D> pointsForRansac = pointCloud; 
            std::vector<Line> foundLines = findAllLines(pointsForRansac, 6);
            std::cout << foundLines.size() << " adet dogru bulundu." << std::endl;
            
            std::cout << "Adim 4: Dogrular analiz ediliyor..." << std::endl;
            std::vector<IntersectionInfo> validIntersections = analyzeLines(foundLines);
            std::cout << validIntersections.size() << " adet gecerli kesisim bulundu (aci >= 60 derece)." << std::endl;

            std::cout << "Adim 5: Sonuclar gorsellestiriliyor..." << std::endl;
            drawProject(pointCloud, foundLines, validIntersections);

            std::cout << "\nAnaliz tamamlandi. Grafik penceresini kapattiktan sonra yeni bir dosya ismi girebilirsiniz." << std::endl;

        } catch (const std::exception& e) {
            // Hata yakalanırsa (örn: dosya bulunamadı), kullanıcıyı bilgilendir ve döngüye devam et
            std::cerr << "\n!!! HATA: " << e.what() << " !!!" << std::endl;
            std::cerr << "Lutfen dosya adinin dogru oldugundan ve dosyanin .exe ile ayni klasorde oldugundan emin olun.\n" << std::endl;
        }
    } // Ana döngünün sonu

    return 0;
}
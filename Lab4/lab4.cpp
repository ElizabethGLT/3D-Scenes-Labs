// ЛР №4. Формирование изображения трехмерной поверхности
// Вариант 1: C++ / Ламберт / Фонг / Торренс-Сперроу / BMP
// Экспорт: STL, OBJ, PLY (ASCII).
// Компиляция MinGW:
// g++ -std=c++17 lab4.cpp -o lab4.exe
// Запуск: lab4.exe config.json

#include <algorithm>
#include <array>
#include <cmath>
#include <cstdint>
#include <cstdio>
#include <cstdlib>
#include <fstream>
#include <iomanip>
#include <iostream>
#include <regex>
#include <sstream>
#include <string>
#include <vector>

struct Vec3 {
    double x=0, y=0, z=0;
    Vec3 operator+(const Vec3& b) const { return {x+b.x,y+b.y,z+b.z}; }
    Vec3 operator-(const Vec3& b) const { return {x-b.x,y-b.y,z-b.z}; }
    Vec3 operator*(double k) const { return {x*k,y*k,z*k}; }
    Vec3 operator/(double k) const { return {x/k,y/k,z/k}; }
};

static double dot(const Vec3& a,const Vec3& b){ return a.x*b.x+a.y*b.y+a.z*b.z; }
static Vec3 cross(const Vec3& a,const Vec3& b){
    return {a.y*b.z-a.z*b.y,a.z*b.x-a.x*b.z,a.x*b.y-a.y*b.x};
}
static double length(const Vec3& v){ return std::sqrt(dot(v,v)); }
static Vec3 normalize(const Vec3& v){
    double l=length(v); return l>1e-12 ? v/l : Vec3{0,0,1};
}
static double clamp01(double x){ return std::max(0.0,std::min(1.0,x)); }

struct Vertex { Vec3 p; };
struct Triangle { int a,b,c; Vec3 normal; };
struct DepthMap { int width=0,height=0; std::vector<double> depth; };
struct Config {
    std::string input="DepthMap_1.dat";
    std::string prefix="result";
    int imageWidth=1200, imageHeight=900;
    double rotationX=-25, rotationY=0, rotationZ=0;
    Vec3 light{0.3,-0.4,1.0};
    std::string formats="stl,obj,ply";
    double ambient=0.18, diffuse=0.78, specular=0.65, shininess=40;
    double roughness=0.35, fresnel=0.04;
};

static std::string readText(const std::string& path){
    std::ifstream f(path);
    if(!f) throw std::runtime_error("Не удалось открыть JSON: "+path);
    std::ostringstream s; s<<f.rdbuf(); return s.str();
}
static std::string getString(const std::string& j,const std::string& key,const std::string& def){
    std::regex r("\""+key+"\"\\s*:\\s*\"([^\"]*)\"");
    std::smatch m; return std::regex_search(j,m,r)?m[1].str():def;
}
static double getNumber(const std::string& j,const std::string& key,double def){
    std::regex r("\""+key+"\"\\s*:\\s*(-?[0-9]+(?:\\.[0-9]+)?)");
    std::smatch m; return std::regex_search(j,m,r)?std::stod(m[1].str()):def;
}
static Config loadConfig(const std::string& path){
    std::string j=readText(path); Config c;
    c.input=getString(j,"file_name",c.input);
    c.prefix=getString(j,"file_prefix",c.prefix);
    c.imageWidth=(int)getNumber(j,"width",c.imageWidth);
    c.imageHeight=(int)getNumber(j,"height",c.imageHeight);
    c.rotationX=getNumber(j,"rotation_x",c.rotationX);
    c.rotationY=getNumber(j,"rotation_y",c.rotationY);
    c.rotationZ=getNumber(j,"rotation_z",c.rotationZ);
    c.light.x=getNumber(j,"x",c.light.x);
    c.light.y=getNumber(j,"y",c.light.y);
    c.light.z=getNumber(j,"z",c.light.z);
    c.ambient=getNumber(j,"ambient",c.ambient);
    c.diffuse=getNumber(j,"diffuse",c.diffuse);
    c.specular=getNumber(j,"specular",c.specular);
    c.shininess=getNumber(j,"shininess",c.shininess);
    c.roughness=getNumber(j,"roughness",c.roughness);
    c.fresnel=getNumber(j,"fresnel",c.fresnel);
    c.formats=getString(j,"formats",c.formats);
    return c;
}

static bool loadDepthMap(const std::string& filename,DepthMap& m){
    std::ifstream f(filename,std::ios::binary);
    if(!f){ std::cerr<<"Не удалось открыть карту глубины: "<<filename<<"\n"; return false; }
    f.seekg(0,std::ios::end); auto fileSize=(std::streamoff)f.tellg(); f.seekg(0);
    // В исходных картах проекта заголовок: два double (Height, Width).
    double hd=0,wd=0; f.read(reinterpret_cast<char*>(&hd),8); f.read(reinterpret_cast<char*>(&wd),8);
    if(!f || hd<1 || wd<1 || hd>100000 || wd>100000 ||
       16+(std::streamoff)(hd*wd*8)!=fileSize){
        // Дополнительно поддерживаем вариант заголовка из двух int.
        f.clear(); f.seekg(0); int hi=0,wi=0;
        f.read(reinterpret_cast<char*>(&hi),4); f.read(reinterpret_cast<char*>(&wi),4);
        if(!f || hi<1 || wi<1 || 8+(std::streamoff)hi*wi*8!=fileSize){
            std::cerr<<"Неверный формат или размер файла карты глубины.\n"; return false;
        }
        m.height=hi; m.width=wi;
    }else{
        m.height=(int)hd; m.width=(int)wd;
    }
    m.depth.resize((size_t)m.width*m.height);
    f.read(reinterpret_cast<char*>(m.depth.data()),(std::streamsize)m.depth.size()*8);
    if(!f){ std::cerr<<"Ошибка чтения массива глубины.\n"; return false; }
    std::cout<<"Карта загружена: "<<m.width<<" x "<<m.height<<"\n";
    return true;
}

static void buildMesh(const DepthMap& m,std::vector<Vertex>& vertices,std::vector<Triangle>& tris){
    vertices.clear(); tris.clear();
    double zmin=1e300,zmax=-1e300,sumX=0,sumY=0,sumZ=0; size_t count=0;
    for(int y=0;y<m.height;y++) for(int x=0;x<m.width;x++){
        double z=m.depth[(size_t)y*m.width+x];
        if(std::isfinite(z)&&z>0){ zmin=std::min(zmin,z); zmax=std::max(zmax,z); sumX+=x;sumY+=y;sumZ+=z;count++; }
    }
    if(!count) return;
    Vec3 center{sumX/count,sumY/count,sumZ/count};
    double zr=std::max(1e-9,zmax-zmin), scaleZ=100.0/zr;
    std::vector<int> index((size_t)m.width*m.height,-1);
    for(int y=0;y<m.height;y++) for(int x=0;x<m.width;x++){
        double z=m.depth[(size_t)y*m.width+x];
        if(std::isfinite(z)&&z>0){
            index[(size_t)y*m.width+x]=(int)vertices.size();
            vertices.push_back({{x-center.x,y-center.y,(z-center.z)*scaleZ}});
        }
    }
    auto addTri=[&](int a,int b,int c){
        Vec3 n=normalize(cross(vertices[b].p-vertices[a].p,vertices[c].p-vertices[a].p));
        tris.push_back({a,b,c,n});
    };
    for(int y=0;y+1<m.height;y++) for(int x=0;x+1<m.width;x++){
        int a=index[(size_t)y*m.width+x], b=index[(size_t)y*m.width+x+1];
        int c=index[(size_t)(y+1)*m.width+x], d=index[(size_t)(y+1)*m.width+x+1];
        // Не соединяем область через отсутствующие (нулевые) точки.
        if(a>=0&&b>=0&&c>=0&&d>=0){ addTri(a,b,d); addTri(a,d,c); }
    }
    std::cout<<"Вершин: "<<vertices.size()<<", треугольников: "<<tris.size()<<"\n";
}

static bool exportSTL(const std::string& file,const std::vector<Vertex>& v,const std::vector<Triangle>& t){
    std::ofstream f(file); if(!f)return false;
    f<<"solid depth_surface\n"<<std::setprecision(9);
    for(auto& q:t){
        auto n=q.normal; f<<" facet normal "<<n.x<<" "<<n.y<<" "<<n.z<<"\n  outer loop\n";
        for(int id:{q.a,q.b,q.c}){auto p=v[id].p;f<<"   vertex "<<p.x<<" "<<p.y<<" "<<p.z<<"\n";}
        f<<"  endloop\n endfacet\n";
    }
    f<<"endsolid depth_surface\n"; return true;
}
static bool exportOBJ(const std::string& file,const std::vector<Vertex>& v,const std::vector<Triangle>& t){
    std::ofstream f(file); if(!f)return false; f<<std::setprecision(9);
    for(auto& q:v) f<<"v "<<q.p.x<<" "<<q.p.y<<" "<<q.p.z<<"\n";
    for(auto& q:t) f<<"vn "<<q.normal.x<<" "<<q.normal.y<<" "<<q.normal.z<<"\n";
    for(size_t i=0;i<t.size();i++){auto q=t[i];f<<"f "<<q.a+1<<"//"<<i+1<<" "<<q.b+1<<"//"<<i+1<<" "<<q.c+1<<"//"<<i+1<<"\n";}
    return true;
}
static bool exportPLY(const std::string& file,const std::vector<Vertex>& v,const std::vector<Triangle>& t){
    std::ofstream f(file); if(!f)return false;
    f<<"ply\nformat ascii 1.0\nelement vertex "<<v.size()
     <<"\nproperty double x\nproperty double y\nproperty double z\nelement face "<<t.size()
     <<"\nproperty list uchar int vertex_indices\nend_header\n"<<std::setprecision(9);
    for(auto& q:v) f<<q.p.x<<" "<<q.p.y<<" "<<q.p.z<<"\n";
    for(auto& q:t) f<<"3 "<<q.a<<" "<<q.b<<" "<<q.c<<"\n";
    return true;
}

static Vec3 rotatePoint(Vec3 p,const Config& c){
    const double k=3.14159265358979323846/180.0;
    double ax=c.rotationX*k, ay=c.rotationY*k, az=c.rotationZ*k;
    double y=p.y*cos(ax)-p.z*sin(ax), z=p.y*sin(ax)+p.z*cos(ax); p.y=y;p.z=z;
    double x=p.x*cos(ay)+p.z*sin(ay); z=-p.x*sin(ay)+p.z*cos(ay);p.x=x;p.z=z;
    x=p.x*cos(az)-p.y*sin(az); y=p.x*sin(az)+p.y*cos(az);p.x=x;p.y=y;
    return p;
}

enum class Model { Lambert, Phong, TorranceSparrow };
static Vec3 shade(Model model,Vec3 n,Vec3 l,Vec3 view,const Config& c){
    n=normalize(n); l=normalize(l); view=normalize(view);
    double ndotl=std::max(0.0,dot(n,l));
    double result=c.ambient;
    if(model==Model::Lambert){
        result+=c.diffuse*ndotl;
    }else if(model==Model::Phong){
        Vec3 r=normalize(n*(2.0*dot(n,l))-l);
        double spec=std::pow(std::max(0.0,dot(r,view)),std::max(1.0,c.shininess));
        result+=c.diffuse*ndotl+c.specular*spec;
    }else{
        // Микрофасетная модель Торренса—Сперроу (GGX + Smith + Schlick).
        Vec3 h=normalize(l+view);
        double ndotv=std::max(1e-5,dot(n,view));
        double ndoth=std::max(0.0,dot(n,h));
        double vdoth=std::max(0.0,dot(view,h));
        double alpha=std::max(0.04,c.roughness); alpha*=alpha;
        double a2=alpha*alpha;
        double denom=ndoth*ndoth*(a2-1.0)+1.0;
        double D=a2/(3.14159265358979323846*denom*denom+1e-9);
        auto G1=[&](double ndot){
            double k=(alpha+1.0)*(alpha+1.0)/8.0;
            return ndot/(ndot*(1.0-k)+k+1e-9);
        };
        double G=G1(ndotl)*G1(ndotv);
        double F=c.fresnel+(1.0-c.fresnel)*std::pow(1.0-vdoth,5.0);
        double spec=(D*G*F)/(4.0*std::max(1e-5,ndotl)*ndotv+1e-9);
        result+=c.diffuse*ndotl+c.specular*spec*ndotl;
    }
    double intensity=clamp01(result);
    return {intensity,intensity,intensity};
}

struct ScreenPoint { double x,y,z; };
static bool saveBMP(const std::string& file,int w,int h,const std::vector<uint8_t>& rgb){
    std::ofstream f(file,std::ios::binary); if(!f)return false;
    int row=((w*3+3)/4)*4, dataSize=row*h, fileSize=54+dataSize;
    auto put16=[&](uint16_t v){f.put((char)(v&255));f.put((char)(v>>8));};
    auto put32=[&](uint32_t v){for(int i=0;i<4;i++)f.put((char)((v>>(8*i))&255));};
    f.put('B');f.put('M');put32(fileSize);put16(0);put16(0);put32(54);
    put32(40);put32(w);put32(h);put16(1);put16(24);put32(0);put32(dataSize);
    put32(2835);put32(2835);put32(0);put32(0);
    std::vector<char> padding((size_t)row-w*3,0);
    for(int y=h-1;y>=0;y--){
        for(int x=0;x<w;x++){
            size_t i=((size_t)y*w+x)*3;
            f.put((char)rgb[i+2]);f.put((char)rgb[i+1]);f.put((char)rgb[i]);
        }
        f.write(padding.data(),padding.size());
    }
    return (bool)f;
}

static void renderBMP(const std::string& filename,Model model,const Config& c,
                      const std::vector<Vertex>& vertices,const std::vector<Triangle>& tris){
    int w=std::max(64,c.imageWidth),h=std::max(64,c.imageHeight);
    std::vector<uint8_t> pixels((size_t)w*h*3,245);
    std::vector<double> zbuf((size_t)w*h,-1e300);
    std::vector<Vec3> points(vertices.size());
    double minX=1e300,maxX=-1e300,minY=1e300,maxY=-1e300,minZ=1e300,maxZ=-1e300;
    for(size_t i=0;i<vertices.size();i++){
        points[i]=rotatePoint(vertices[i].p,c);
        auto p=points[i];minX=std::min(minX,p.x);maxX=std::max(maxX,p.x);
        minY=std::min(minY,p.y);maxY=std::max(maxY,p.y);minZ=std::min(minZ,p.z);maxZ=std::max(maxZ,p.z);
    }
    double spanX=std::max(1e-9,maxX-minX),spanY=std::max(1e-9,maxY-minY);
    double scale=0.88*std::min((w-1)/spanX,(h-1)/spanY);
    double cx=(minX+maxX)*0.5,cy=(minY+maxY)*0.5;
    Vec3 light=normalize(c.light), view{0,0,1};
    for(const auto& tri:tris){
        ScreenPoint p[3];
        int ids[3]={tri.a,tri.b,tri.c};
        for(int k=0;k<3;k++){
            Vec3 q=points[ids[k]];
            p[k]={(q.x-cx)*scale+w*0.5,(q.y-cy)*scale+h*0.5,q.z};
        }
        double area=(p[1].x-p[0].x)*(p[2].y-p[0].y)-(p[1].y-p[0].y)*(p[2].x-p[0].x);
        if(std::abs(area)<1e-10)continue;
        int x0=std::max(0,(int)std::floor(std::min({p[0].x,p[1].x,p[2].x})));
        int x1=std::min(w-1,(int)std::ceil(std::max({p[0].x,p[1].x,p[2].x})));
        int y0=std::max(0,(int)std::floor(std::min({p[0].y,p[1].y,p[2].y})));
        int y1=std::min(h-1,(int)std::ceil(std::max({p[0].y,p[1].y,p[2].y})));
        Vec3 n=normalize(rotatePoint(tri.normal,c));
        for(int y=y0;y<=y1;y++)for(int x=x0;x<=x1;x++){
            double px=x+0.5,py=y+0.5;
            double a=((p[1].x-px)*(p[2].y-py)-(p[1].y-py)*(p[2].x-px))/area;
            double b=((p[2].x-px)*(p[0].y-py)-(p[2].y-py)*(p[0].x-px))/area;
            double d=1.0-a-b;
            if(a<-1e-8||b<-1e-8||d<-1e-8)continue;
            double z=a*p[0].z+b*p[1].z+d*p[2].z;
            size_t idx=(size_t)y*w+x;
            if(z<=zbuf[idx])continue;
            zbuf[idx]=z;
            double intensity=shade(model,n,light,view,c).x;
            uint8_t col=(uint8_t)std::round(255.0*intensity);
            pixels[idx*3]=col;pixels[idx*3+1]=col;pixels[idx*3+2]=col;
        }
    }
    if(!saveBMP(filename,w,h,pixels)) std::cerr<<"Не удалось сохранить "<<filename<<"\n";
    else std::cout<<"Изображение сохранено: "<<filename<<"\n";
}

int main(int argc,char** argv){
    try{
        std::string configFile=argc>1?argv[1]:"config.json";
        Config c=loadConfig(configFile);
        DepthMap map;
        if(!loadDepthMap(c.input,map))return 1;
        std::vector<Vertex> vertices;std::vector<Triangle> triangles;
        buildMesh(map,vertices,triangles);
        if(triangles.empty()){std::cerr<<"Не удалось построить поверхность.\n";return 1;}

        // Формируем отдельное BMP для каждой модели отражения.
        renderBMP(c.prefix+"_lambert.bmp",Model::Lambert,c,vertices,triangles);
        renderBMP(c.prefix+"_phong.bmp",Model::Phong,c,vertices,triangles);
        renderBMP(c.prefix+"_torrance_sparrow.bmp",Model::TorranceSparrow,c,vertices,triangles);

        // Доступны три ASCII-формата, требуемые методичкой.
        std::stringstream ss(c.formats);std::string fmt;
        while(std::getline(ss,fmt,',')){
            fmt.erase(std::remove_if(fmt.begin(),fmt.end(),[](unsigned char ch){return std::isspace(ch);}),fmt.end());
            std::string file=c.prefix+"."+fmt;
            bool ok=false;
            if(fmt=="stl")ok=exportSTL(file,vertices,triangles);
            else if(fmt=="obj")ok=exportOBJ(file,vertices,triangles);
            else if(fmt=="ply")ok=exportPLY(file,vertices,triangles);
            else std::cerr<<"Неизвестный формат экспорта: "<<fmt<<"\n";
            if(ok)std::cout<<"Модель сохранена: "<<file<<"\n";
            else if(fmt=="stl"||fmt=="obj"||fmt=="ply")std::cerr<<"Ошибка экспорта: "<<file<<"\n";
        }
        std::cout<<"Готово.\n";
    }catch(const std::exception& e){std::cerr<<"Ошибка: "<<e.what()<<"\n";return 1;}
    return 0;
}

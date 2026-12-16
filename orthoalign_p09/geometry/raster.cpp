#include <algorithm>
#include <cmath>
#include <cstdint>

// Parcours rapide des triangles déjà devant le plan proche.
// La version Python conserve le découpage des triangles qui le traversent.
extern "C" void draw(const double* vertices, const int64_t* faces, int count,
                     const double* K, int width, int height, double offset,
                     double* depth, int32_t* ids, int id) {
    for (int i = 0; i < count; ++i) {
        double x[3], y[3], z[3];
        for (int j = 0; j < 3; ++j) {
            const double* v = vertices + 3 * faces[3*i+j];
            z[j] = v[2];
            x[j] = K[0]*v[0]/z[j]+K[2];
            y[j] = K[4]*v[1]/z[j]+K[5];
        }
        const double area = (x[1]-x[0])*(y[2]-y[0]) - (x[2]-x[0])*(y[1]-y[0]);
        if (std::abs(area)<1e-14 || !std::isfinite(area)) continue;
        const int x0 = std::clamp(std::ceil(*std::min_element(x,x+3)-offset),0.,double(width));
        const int x1 = std::clamp(std::floor(*std::max_element(x,x+3)-offset),-1.,double(width-1));
        const int y0 = std::clamp(std::ceil(*std::min_element(y,y+3)-offset),0.,double(height));
        const int y1 = std::clamp(std::floor(*std::max_element(y,y+3)-offset),-1.,double(height-1));
        for (int row=y0; row<=y1; ++row) {
            for (int col=x0; col<=x1; ++col) {
                double u=col+offset, v=row+offset;
                double a=((x[1]-u)*(y[2]-v)-(x[2]-u)*(y[1]-v))/area;
                double b=((x[2]-u)*(y[0]-v)-(x[0]-u)*(y[2]-v))/area;
                double c=1.-a-b;
                if (std::min({a,b,c}) < -1e-9) continue;
                double d=1./(a/z[0]+b/z[1]+c/z[2]);
                int index = row*width+col;
                if (d>0 && d<depth[index]) {
                    depth[index]=d;
                    ids[index]=id;
                }
            }
        }
    }
}

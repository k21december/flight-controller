#pragma once

#include <cmath>

namespace fc {

template <int N, int M>
struct Mat {
    float a[N * M];

    Mat() {
        for (int i = 0; i < N * M; ++i) {
            a[i] = 0.f;
        }
    }

    float operator()(int r, int c) const { return a[r * M + c]; }
    float& operator()(int r, int c) { return a[r * M + c]; }
};

template <int N, int M, int P>
inline Mat<N, P> mul(const Mat<N, M>& a, const Mat<M, P>& b) {
    Mat<N, P> c;
    for (int i = 0; i < N; ++i) {
        for (int k = 0; k < M; ++k) {
            float aik = a(i, k);
            for (int j = 0; j < P; ++j) {
                c(i, j) += aik * b(k, j);
            }
        }
    }
    return c;
}

template <int N, int M>
inline Mat<N, M> add(const Mat<N, M>& a, const Mat<N, M>& b) {
    Mat<N, M> c;
    for (int i = 0; i < N * M; ++i) {
        c.a[i] = a.a[i] + b.a[i];
    }
    return c;
}

template <int N, int M>
inline Mat<N, M> sub(const Mat<N, M>& a, const Mat<N, M>& b) {
    Mat<N, M> c;
    for (int i = 0; i < N * M; ++i) {
        c.a[i] = a.a[i] - b.a[i];
    }
    return c;
}

template <int N, int M>
inline Mat<M, N> transpose(const Mat<N, M>& a) {
    Mat<M, N> b;
    for (int i = 0; i < N; ++i) {
        for (int j = 0; j < M; ++j) {
            b(j, i) = a(i, j);
        }
    }
    return b;
}

template <int N>
inline Mat<N, N> identity() {
    Mat<N, N> I;
    for (int i = 0; i < N; ++i) {
        I(i, i) = 1.f;
    }
    return I;
}

// out = a * b, written in place so a 15x15 product needs no stack temporary.
// out must not alias a or b.
template <int N, int M, int P>
inline void mulInto(Mat<N, P>& out, const Mat<N, M>& a, const Mat<M, P>& b) {
    for (int i = 0; i < N * P; ++i) {
        out.a[i] = 0.f;
    }
    for (int i = 0; i < N; ++i) {
        for (int k = 0; k < M; ++k) {
            float aik = a(i, k);
            for (int j = 0; j < P; ++j) {
                out(i, j) += aik * b(k, j);
            }
        }
    }
}

// out = a * b^T without building the transpose. out must not alias a or b.
template <int N, int M, int P>
inline void mulABtInto(Mat<N, P>& out, const Mat<N, M>& a, const Mat<P, M>& b) {
    for (int i = 0; i < N; ++i) {
        for (int j = 0; j < P; ++j) {
            float s = 0.f;
            for (int k = 0; k < M; ++k) {
                s += a(i, k) * b(j, k);
            }
            out(i, j) = s;
        }
    }
}

inline bool invert3(const Mat<3, 3>& m, Mat<3, 3>& inv) {
    const float a = m(0, 0), b = m(0, 1), c = m(0, 2);
    const float d = m(1, 0), e = m(1, 1), f = m(1, 2);
    const float g = m(2, 0), h = m(2, 1), i = m(2, 2);
    const float A = e * i - f * h;
    const float B = f * g - d * i;
    const float C = d * h - e * g;
    const float D = c * h - b * i;
    const float E = a * i - c * g;
    const float F = b * g - a * h;
    const float G = b * f - c * e;
    const float H = c * d - a * f;
    const float I = a * e - b * d;
    const float det = a * A + b * B + c * C;
    if (std::fabs(det) < 1e-12f) {
        return false;
    }
    const float s = 1.f / det;
    inv(0, 0) = A * s;
    inv(0, 1) = D * s;
    inv(0, 2) = G * s;
    inv(1, 0) = B * s;
    inv(1, 1) = E * s;
    inv(1, 2) = H * s;
    inv(2, 0) = C * s;
    inv(2, 1) = F * s;
    inv(2, 2) = I * s;
    return true;
}

}  // namespace fc

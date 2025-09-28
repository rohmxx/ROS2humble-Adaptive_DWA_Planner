#include <iostream>
#include <cmath>
#include <limits>
using namespace std;

int main() {
    const double lambda1 = 1.0;
    const double rho1 = 10.0;
    const double safe_distance = 0.5;

    double min_dist;
    cout << "Enter min_dist: ";
    cin >> min_dist;

    // avoid division by zero or negative ratio
    double ratio = max(min_dist / safe_distance, 1e-3);

    double adaptive_weight = lambda1 * (log(ratio) / log(rho1));

    if (adaptive_weight < 0)
        adaptive_weight = 0;
    else if (adaptive_weight > lambda1)
        adaptive_weight = lambda1;

    cout << "Adaptive weight = " << adaptive_weight << endl;

    return 0;
}

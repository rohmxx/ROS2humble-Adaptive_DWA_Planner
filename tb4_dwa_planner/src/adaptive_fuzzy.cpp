#include <iostream>
#include <cmath>
#include <cstring>

using namespace std;

// ---------------- Triangular Membership ----------------
double triangular(double x, double a, double b, double c)
{
    if (x <= a || x >= c)
        return 0.0;
    else if (x == b)
        return 1.0;
    else if (x < b)
        return (x - a) / (b - a);
    else
        return (c - x) / (c - b);
}

// ---------------- Fuzzification ----------------
void fuzzifyGD(double gd, double *O, double *PS, double *PM, double *PB, double *PH)
{
    *O  = triangular(gd, 0.0, 0.0, 2.0);
    *PS = triangular(gd, 1.0, 3.0, 5.0);
    *PM = triangular(gd, 2.0, 5.0, 8.0);
    *PB = triangular(gd, 5.0, 7.0, 9.0);
    *PH = triangular(gd, 8.0, 10.0, 10.0);

    cout << "[DEBUG] GD fuzzification:" << endl;
    cout << "   O=" << *O << " PS=" << *PS << " PM=" << *PM << " PB=" << *PB << " PH=" << *PH << endl;
}

void fuzzifyOD(double od, double *O, double *PS, double *PM, double *PB, double *PH)
{
    *O  = triangular(od, 0.0, 0.0, 1.0);
    *PS = triangular(od, 0.0, 1.0, 2.0);
    *PM = triangular(od, 1.0, 1.0, 3.0);
    *PB = triangular(od, 2.0, 3.5, 5.0);
    *PH = triangular(od, 4.0, 6.0, 6.0);

    cout << "[DEBUG] OD fuzzification:" << endl;
    cout << "   O=" << *O << " PS=" << *PS << " PM=" << *PM << " PB=" << *PB << " PH=" << *PH << endl;
}

// ---------------- Linguistic to crisp value ----------------
double fuzzyOutputValue(const char *label)
{
    if (strcmp(label, "O") == 0)  return 0.0;
    if (strcmp(label, "PS") == 0) return 0.25;
    if (strcmp(label, "PM") == 0) return 0.5;
    if (strcmp(label, "PB") == 0) return 0.75;
    if (strcmp(label, "PH") == 0) return 1.0;
    return 0.0; // default
}

// ---------------- Rule Base (Beta) ----------------
const char* betaRule(const char* gd, const char* od)
{
    static const char* labels[] = {"O","PS","PM","PB","PH"};

    // Rule table for β (from Table 1)
    static const char* betaTable[5][5] = {
        {"PS","PS","O","O","O"},     // Gd=O
        {"PM","PS","PS","O","O"},    // Gd=PS
        {"PB","PM","PS","PS","O"},   // Gd=PM
        {"PH","PB","PM","PS","PS"},  // Gd=PB
        {"PH","PH","PB","PM","PS"}   // Gd=PH
    };

    int i=-1,j=-1;
    for(int k=0;k<5;k++){
        if(strcmp(gd,labels[k])==0) i=k;
        if(strcmp(od,labels[k])==0) j=k;
    }
    if(i==-1 || j==-1) return "O"; // default safe
    return betaTable[i][j];
}

// ---------------- Rule Base (Gamma) ----------------
const char* gammaRule(const char* gd, const char* od)
{
    static const char* labels[] = {"O","PS","PM","PB","PH"};

    // Rule table for γ (from Table 2)
    static const char* gammaTable[5][5] = {
        {"O","O","O","O","PS"},      // Gd=O
        {"O","O","O","PS","PM"},     // Gd=PS
        {"O","O","PS","PM","PB"},    // Gd=PM
        {"O","PS","PM","PB","PH"},   // Gd=PB
        {"PS","PS","PM","PB","PH"}   // Gd=PH
    };

    int i=-1,j=-1;
    for(int k=0;k<5;k++){
        if(strcmp(gd,labels[k])==0) i=k;
        if(strcmp(od,labels[k])==0) j=k;
    }
    if(i==-1 || j==-1) return "O"; // default safe
    return gammaTable[i][j];
}

// ---------------- Main fuzzy evaluation ----------------
void fuzzyEvaluate(double gd, double od, double *beta, double *gamma)
{
    double gdO, gdPS, gdPM, gdPB, gdPH;
    double odO, odPS, odPM, odPB, odPH;

    fuzzifyGD(gd, &gdO, &gdPS, &gdPM, &gdPB, &gdPH);
    fuzzifyOD(od, &odO, &odPS, &odPM, &odPB, &odPH);

    // pick max membership label for GD
    const char *gdLabel = "O";
    double maxGD = gdO;
    if (gdPS > maxGD) { gdLabel = "PS"; maxGD = gdPS; }
    if (gdPM > maxGD) { gdLabel = "PM"; maxGD = gdPM; }
    if (gdPB > maxGD) { gdLabel = "PB"; maxGD = gdPB; }
    if (gdPH > maxGD) { gdLabel = "PH"; maxGD = gdPH; }

    cout << "[DEBUG] Selected GD label = " << gdLabel << " (μ=" << maxGD << ")" << endl;

    // pick max membership label for OD
    const char *odLabel = "O";
    double maxOD = odO;
    if (odPS > maxOD) { odLabel = "PS"; maxOD = odPS; }
    if (odPM > maxOD) { odLabel = "PM"; maxOD = odPM; }
    if (odPB > maxOD) { odLabel = "PB"; maxOD = odPB; }
    if (odPH > maxOD) { odLabel = "PH"; maxOD = odPH; }

    cout << "[DEBUG] Selected OD label = " << odLabel << " (μ=" << maxOD << ")" << endl;

    // apply rules
    const char *betaLabel = betaRule(gdLabel, odLabel);
    const char *gammaLabel = gammaRule(gdLabel, odLabel);

    cout << "[DEBUG] Beta rule fired: (" << gdLabel << "," << odLabel << ") -> " << betaLabel << endl;
    cout << "[DEBUG] Gamma rule fired: (" << gdLabel << "," << odLabel << ") -> " << gammaLabel << endl;

    *beta = fuzzyOutputValue(betaLabel);
    *gamma = fuzzyOutputValue(gammaLabel);

    cout << "[DEBUG] Crisp Beta = " << *beta << ", Crisp Gamma = " << *gamma << endl;
}

// ---------------- Main ----------------
int main()
{
    double gd, od;
    double beta, gamma;

    cout << "Enter GD (distance to goal): ";
    cin >> gd;
    cout << "Enter OD (nearest obstacle distance): ";
    cin >> od;

    fuzzyEvaluate(gd, od, &beta, &gamma);

    cout << "\nFuzzy Evaluation Results:" << endl;
    cout << "  Beta  = " << beta << endl;
    cout << "  Gamma = " << gamma << endl;

    return 0;
}

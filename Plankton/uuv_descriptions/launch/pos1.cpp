#include <iostream>
#include <cmath>
float calculatePosition (float velocity[], float time[], int n)
{
    float position = 0.0;
    for (int i=0; i<n; i++)
    {
        float deltaT = time[i]-time[i-1];
        float averageVelocity = (velocity [i]+velocity [i-1])/2.0;
        position  = + averageVelocity * deltaT;
    }
        return position ;
}
int main()
{
    int n;
    std::cout<<"Enter the no: of datapoints:";
    std :: cin>>n;
    float * velocity = new float[n];
    float * time = new float[n];
    std:: cout <<"Enter the velocity and time";
    datapoints :  "<< std :: endl";
    for (int i=0; i<n; i++)
    {
        std :: cout << "velocity" << i+1<<":";
        std :: cin >> velocity [i];
        std :: cout<<"Time"<<i+1<<":";
        std :: cin >> time[i];
    }
    float position = calculatePosition(velocity, time, n);
    std :: cout <<"The position is:"<< position << std :: endl;
    delete []velocity ;
    delete []time;
    return 0;
    }



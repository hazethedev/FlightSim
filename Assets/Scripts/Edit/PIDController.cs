
using System;
using UnityEngine;

namespace OTTO.Controller.Vehicle.Settings
{
    [CreateAssetMenu(menuName = "OTTO/Controller/Settings/PID Controller Settings")]
    public class PIDController : ScriptableObject
    {
        public float ProportionalGain;
        public float IntegralGain;
        public float DerivativeGain;

        public float OutputMin = -1;
        public float OutputMax = 1;
        public float IntegralSaturation;
        public DerivativeMeasurement DerivativeMeasurement;

        private float m_ValueLast;
        private float m_ErrorLast;
        private float m_IntegrationStored;
        private float m_Velocity;
        private bool m_DerivativeInitialized;

        public float Tick(float deltaTime, float currentValue, float targetValue)
        {
            if (deltaTime <= 0) throw new ArgumentOutOfRangeException("arg: 'deltaTime' out of range");

            float error = targetValue - currentValue;

            //calculate P term
            float P = ProportionalGain * error;

            //calculate I term
            m_IntegrationStored = Mathf.Clamp(m_IntegrationStored + (error * deltaTime), -IntegralSaturation, IntegralSaturation);
            float I = IntegralGain * m_IntegrationStored;

            //calculate both D terms
            float errorRateOfChange = (error - m_ErrorLast) / deltaTime;
            m_ErrorLast = error;

            float valueRateOfChange = (currentValue - m_ValueLast) / deltaTime;
            m_ValueLast = currentValue;
            m_Velocity = valueRateOfChange;

            //choose D term to use
            float deriveMeasure = 0;

            if (m_DerivativeInitialized)
            {
                if (DerivativeMeasurement == DerivativeMeasurement.Velocity)
                {
                    deriveMeasure = -valueRateOfChange;
                }
                else
                {
                    deriveMeasure = errorRateOfChange;
                }
            }
            else
            {
                m_DerivativeInitialized = true;
            }

            float D = DerivativeGain * deriveMeasure;

            float result = P + I + D;

            return Mathf.Clamp(result, OutputMin, OutputMax);
        }

        public void ResetValues()
        {
            m_ValueLast = 0f;
            m_ErrorLast = 0f;
            m_IntegrationStored = 0f;
            m_Velocity = 0f;
            m_DerivativeInitialized = false;
        }
    }

    public enum DerivativeMeasurement
    {
        Velocity,
        ErrorRateOfChange
    }
}
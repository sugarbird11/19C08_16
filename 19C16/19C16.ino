// Arduino pin assignment
#define PIN_IR A0

// configurable parameters
#define LOOP_INTERVAL 20    // Loop Interval (unit: msec)
#define _EMA_ALPHA    0.7   // EMA weight of new sample (range: 0 to 1)
                            // Setting EMA to 1 effectively disables EMA filter.

// global variables
unsigned long last_sampling_time; // unit: msec
int ema;                          // Voltage values from the IR sensor (0 ~ 1023)

void setup()
{
  Serial.begin(1000000);    // 1,000,000 bps

  last_sampling_time = 0;

  return;
  while(1) {
    while (Serial.available() == 0)
      ;
    Serial.read();  // wait for <Enter> key
    ir_sensor_filtered(900, 0.5, 2);
  }
}

void loop()
{
  unsigned int raw, filtered;           // Voltage values from the IR sensor (0 ~ 1023)

  // wait until next sampling time.
  if (millis() < (last_sampling_time + LOOP_INTERVAL))
    return;
  last_sampling_time += LOOP_INTERVAL;

  // Take a median value from multiple measurements
  filtered = ir_sensor_filtered(10, 0.5, 2);

  // Take a single measurement
  raw = analogRead(PIN_IR);

  // Calculate EMA
  ema = _EMA_ALPHA * ema + (1.0 - _EMA_ALPHA) * raw;

  // Oupput the raw, filtered, and EMA values for comparison purpose
  Serial.print("MIN:"); Serial.print(0);              Serial.print(",");
  Serial.print("RAW:"); Serial.print(raw);            Serial.print(",");
  Serial.print("EMA:"); Serial.print(ema + 100);      Serial.print(",");
  Serial.print("FLT:"); Serial.print(filtered + 200); Serial.print(",");
  Serial.print("MAX:"); Serial.println(900);
}

int compare(const void *a, const void *b) {
  return (*(unsigned int *)a - *(unsigned int *)b);
}

unsigned int ir_sensor_filtered(unsigned int n, float position, int verbose)
{
  // Eliminate spiky noise of an IR distance sensor by repeating measurement and taking a middle value
  // n: number of measurement repetition
  // position: the percentile of the sample to be taken (0.0 <= position <= 1.0)
  // verbose: 0 - normal operation, 1 - observing the internal procedures, and 2 - calculating elapsed time.
  // Example 1: ir_sensor_filtered(n, 0.5, 0) => return the median value among the n measured samples.
  // Example 2: ir_sensor_filtered(n, 0.0, 0) => return the smallest value among the n measured samples.
  // Example 3: ir_sensor_filtered(n, 1.0, 0) => return the largest value among the n measured samples.

  // The output of Sharp infrared sensor includes lots of spiky noise.
  // To eliminate such a spike, ir_sensor_filtered() performs the following two steps:
  // Step 1. Repeat measurement n times and collect n * position smallest samples, where 0 <= postion <= 1.
  // Step 2. Return the position'th sample after sorting the collected samples.

  // returns 0, if any error occurs

  unsigned int *ir_val, ret_val;
  unsigned int start_time;
 
  if (verbose >= 2)
    start_time = millis(); 

  if ((n == 0) || (n > 1000) || (position < 0.0) || (position > 1))
    return 0;
    
  if (position == 1.0)
    position = 0.999;

  if (verbose == 1) {
    Serial.print("n: "); Serial.print(n);
    Serial.print(", position: "); Serial.print(position); 
    Serial.print(", ret_idx: ");  Serial.println((unsigned int)(n * position)); 
  }

  ir_val = (unsigned int *)malloc(sizeof(unsigned int) * (n+1));
  if (ir_val == NULL)
    return 0;

  if (verbose == 1)
    Serial.print("IR:");
  
  for (int i = 1; i < n+1; i++) {
    ir_val[i] = analogRead(PIN_IR);
    if (verbose == 1) {
        Serial.print(" ");
        Serial.print(ir_val[i]);
    }
  }

  if (verbose == 1)
    Serial.print  ("  => ");

  // 초기 힙 생성 (최소 힙)
  for (int i=2; i<n; i++) {
    int cur_idx = i;
    
    while (cur_idx > 1) {
      if (ir_val[cur_idx/2] > ir_val[cur_idx]) {
        swap(ir_val[cur_idx/2], ir_val[cur_idx]);
        cur_idx /= 2;
      }
      
      else {
        break;
      }
    }
  }

  // 힙 정렬
  int last_idx = n+1; // 1 이상
  for (int i=0; i<n; i++) {
    int cur_idx = 1;
    last_idx--;
    swap(ir_val[1], ir_val[last_idx]);
    
    if (last_idx == (unsigned int)(1 + n*position)) {
      ret_val = ir_val[last_idx];
      break;
    }

    while (2*cur_idx <= last_idx) {
      if (ir_val[cur_idx] < min(ir_val[2*cur_idx], (2*cur_idx+1 <= last_idx ? ir_val[2*cur_idx + 1] : 0))) {
        break;
      }
      else if (ir_val[2*cur_idx] < (2*cur_idx+1 <= last_idx ? ir_val[2*cur_idx + 1] : 0)) {
        swap(ir_val[cur_idx], ir_val[2*cur_idx]);
      }
      else if (ir_val[2*cur_idx] > (2*cur_idx+1 <= last_idx ? ir_val[2*cur_idx + 1] : 0)) {
        swap(ir_val[cur_idx], ir_val[2*cur_idx+1]);
      }
    }

    while (2 * cur_idx <= last_idx) {
      int left  = 2 * cur_idx;
      int right = 2 * cur_idx + 1;
      int smaller = left;
      if (right <= last_idx && ir_val[right] < ir_val[left]) {
          smaller = right;
      }
      
      if (ir_val[cur_idx] <= ir_val[smaller]) {
          break;
      }
      
      swap(ir_val[cur_idx], ir_val[smaller]);
      cur_idx = smaller;
    }
  }

  if (verbose == 1) {
    Serial.print(" :: ");
    Serial.println(ret_val);
  }
  free(ir_val);

  if (verbose >= 2) {
    Serial.print("Elapsed time: "); Serial.print(millis() - start_time); Serial.println("ms");
  }
  
  return ret_val;
}

void swap(unsigned int &val1, unsigned int &val2) {
  unsigned int temp;
  temp = val1;
  val1 = val2;
  val2 = temp;
}

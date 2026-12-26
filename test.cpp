#include <juce_audio_processors/juce_audio_processors.h>
#include <cstdio>
juce::AudioProcessor* JUCE_CALLTYPE createPluginFilter();
int main() {
  juce::ScopedJuceInitialiser_GUI init;
  std::unique_ptr<juce::AudioProcessor> p (createPluginFilter());
  p->prepareToPlay(48000,256); juce::AudioBuffer<float> b(2,256); juce::MidiBuffer m;
  double ph=0; int cross=0, count=0; float last=0; bool finite=true;
  for (int k=0;k<750;++k) {
    for (int i=0;i<256;++i) { ph+=2*3.141592653589793*224.0/48000; float v=0.3f*(float)std::sin(ph); b.setSample(0,i,v); b.setSample(1,i,v); }
    p->processBlock(b,m);
    for (int i=0;i<256;++i) { float y=b.getSample(0,i); finite&=std::isfinite(y); if (k>200) { if (last<=0 && y>0) ++cross; ++count; } last=y; }
  }
  double f=cross*48000.0/count; printf("in 224.00 Hz -> out %.2f Hz (target A3 220), finite=%d\n",f,finite);
  return finite && std::abs(f-220)<3 ? 0 : 1;
}

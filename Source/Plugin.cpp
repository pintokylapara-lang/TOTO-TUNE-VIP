#include <juce_audio_utils/juce_audio_utils.h>
#include <juce_dsp/juce_dsp.h>
using namespace juce;
namespace {
struct P { const char* id; const char* name; float lo, hi, def; };
const P knobs[] = {{"in","IN dB",-24,24,0},{"out","OUT dB",-24,24,0},{"gate","GATE dB",-80,-10,-60},
 {"speed","TUNE ms",1,200,30},{"amount","TUNE %",0,100,100},{"low","LOW dB",-12,12,0},{"mid","MID dB",-12,12,0},
 {"midf","MID Hz",200,6000,1500},{"high","HIGH dB",-12,12,0},{"thr","COMP dB",-48,0,-18},{"ratio","RATIO",1,12,3},
 {"drive","DRIVE %",0,100,0},{"chorus","CHORUS %",0,100,0},{"delay","DELAY %",0,100,0},{"verb","REVERB %",0,100,0},{"ceil","LIMIT dB",-12,0,-1}};
const char* mods[] = {"Gate","Tune","EQ","Comp","Drive","Chorus","Delay","Reverb","Limit"};
const int W = 1024, AN = 2048, SC = 2048;
const Colour pink (0xffff5ce1), panel (0xff14121a);
}
struct TotoProc : AudioProcessor {
  AudioProcessorValueTreeState s;
  static AudioProcessorValueTreeState::ParameterLayout layout() {
    AudioProcessorValueTreeState::ParameterLayout l;
    for (auto& k : knobs) l.add (std::make_unique<AudioParameterFloat> (ParameterID{k.id,1}, k.name, NormalisableRange<float>(k.lo,k.hi), k.def));
    for (auto* m : mods) l.add (std::make_unique<AudioParameterBool> (ParameterID{m,1}, m, String(m)=="Gate"||String(m)=="Tune"||String(m)=="EQ"||String(m)=="Comp"||String(m)=="Limit"));
    l.add (std::make_unique<AudioParameterBool> (ParameterID{"bypass",1}, "Bypass", false));
    l.add (std::make_unique<AudioParameterChoice> (ParameterID{"key",1}, "Key", StringArray{"C","C#","D","D#","E","F","F#","G","G#","A","A#","B"}, 0));
    l.add (std::make_unique<AudioParameterChoice> (ParameterID{"scale",1}, "Scale", StringArray{"Chromatic","Major","Minor"}, 0));
    return l;
  }
  TotoProc() : AudioProcessor (BusesProperties().withInput("In",AudioChannelSet::stereo()).withOutput("Out",AudioChannelSet::stereo())), s (*this,nullptr,"TOTO",layout()) {}
  float v (const char* id) const { return s.getRawParameterValue(id)->load(); }
  double sr = 44100; float ring[2][4096] {}, mono[AN] {}, phase = 0.5f, ratio = 1, gateG = 1, env = 0; int w = 0, mw = 0, hop = 0; float target = 1, half = W/2, halfT = W/2;
  std::atomic<float> hz {0}, goal {0}, gr {0}, scopeIn[SC], scopeOut[SC]; std::atomic<int> sp {0};
  using F = dsp::ProcessorDuplicator<dsp::IIR::Filter<float>, dsp::IIR::Coefficients<float>>;
  F lo, mid, hi; dsp::Chorus<float> chorus; dsp::Reverb verb; dsp::Limiter<float> lim; dsp::DelayLine<float> dl {192000};
  void prepareToPlay (double r, int n) override {
    sr = r; dsp::ProcessSpec sp_ {r, (uint32) n, 2};
    lo.prepare(sp_); mid.prepare(sp_); hi.prepare(sp_); chorus.prepare(sp_); verb.prepare(sp_); lim.prepare(sp_); dl.prepare(sp_);
    lo.reset(); mid.reset(); hi.reset(); zeromem(ring,sizeof ring); setLatencySamples (W/2);
  }
  void releaseResources() override {}
  bool isBusesLayoutSupported (const BusesLayout& b) const override { return b.getMainInputChannelSet()==AudioChannelSet::stereo() && b.getMainOutputChannelSet()==AudioChannelSet::stereo(); }
  // YIN pitch detector
  void detect() {
    float x[AN]; for (int i=0;i<AN;++i) x[i]=mono[(mw+i)%AN];
    const int minT = (int)(sr/1000), maxT = jmin ((int)(sr/70), AN/2-1); float sum=0, d[AN/2] {}; int best=0; double e=0;
    for (int i=0;i<AN;++i) e += x[i]*x[i];
    if (e/AN > 1e-5) for (int t=1;t<=maxT;++t) { float a=0; for (int i=0;i<AN/2;++i) { float q=x[i]-x[i+t]; a+=q*q; }
        sum+=a; d[t]= sum>0 ? a*t/sum : 1;
        if (t>minT+1 && d[t-1]<0.15f && d[t]>d[t-1]) { best=t-1; break; } }
    if (!best) { hz=0; goal=0; target=1; return; }
    float a=d[best-1], b=d[best], c=d[best+1], den=a-2*b+c; float f=(float)sr/(best + (den!=0 ? 0.5f*(a-c)/den : 0));
    float note = 69 + 12*std::log2(f/440); int sc=(int)v("scale"), key=(int)v("key"); float near=0, dist=99;
    const int masks[] = {0xfff, 0xab5, 0x5ad};
    for (int n=(int)note-2;n<=(int)note+3;++n) if (masks[sc]>>((n-key+120)%12)&1) if (std::abs(n-note)<dist) { dist=std::abs(n-note); near=(float)n; }
    hz=f; goal=440*std::pow(2.f,(near-69)/12); target=std::pow(2.f,(near-note)*v("amount")/1200);
    const float T=(float)sr/f; halfT=jmax(1.f,std::round(W*0.5f/T))*T;
  }
  void processBlock (AudioBuffer<float>& buf, MidiBuffer&) override {
    ScopedNoDenormals nd; const int n=buf.getNumSamples(); if (buf.getNumChannels()<2) return;
    const bool byp=v("bypass")>0.5f; auto on=[&](const char* m){ return !byp && v(m)>0.5f; };
    if (!byp) buf.applyGain (Decibels::decibelsToGain(v("in")));
    const float glide = 1-std::exp(-1.f/(float)(v("speed")*0.001*sr)), thr=v("thr"), rat=v("ratio"), gth=Decibels::decibelsToGain(v("gate")), dr=1+v("drive")*0.09f;
    const float att=std::exp(-1.f/(0.005f*(float)sr)), rel=std::exp(-1.f/(0.1f*(float)sr)); float worst=0;
    int pos=sp.load();
    for (int i=0;i<n;++i) {
      float in[2] {buf.getSample(0,i), buf.getSample(1,i)}; float m=(in[0]+in[1])*0.5f;
      mono[mw]=m; mw=(mw+1)%AN; if (++hop>=512) { hop=0; detect(); }
      const bool tune=on("Tune") && hz>0;
      if (tune) ratio += (target-ratio)*glide; else ratio=1;
      half += ((tune?halfT:W*0.5f)-half)*0.002f; const float L=2*half;
      if (tune) { phase += (1-ratio)/L; phase -= std::floor(phase); } else phase=0.5f;
      gateG += ((on("Gate") && std::abs(m)<gth ? 0.f : 1.f)-gateG) * (std::abs(m)<gth ? 0.0005f : 0.02f);
      for (int c=0;c<2;++c) {
        ring[c][w]=in[c]*gateG; float y=0;
        for (int k=0;k<2;++k) { float p=phase+0.5f*k; p-=std::floor(p); float r=w-p*L+4096; int j=(int)r; float fr=r-j;
          float g=std::sin(MathConstants<float>::pi*p); y+=g*g*(ring[c][j&4095]*(1-fr)+ring[c][(j+1)&4095]*fr); }
        buf.setSample(c,i,y);
      }
      w=(w+1)&4095;
      scopeIn[pos]=m; pos=(pos+1)%SC;
    }
    dsp::AudioBlock<float> bl (buf); dsp::ProcessContextReplacing<float> cx (bl);
    if (on("EQ")) {
      // ArrayCoefficients: no allocation on the audio thread
      using C=dsp::IIR::ArrayCoefficients<float>; auto g=[&](const char* id){ return Decibels::decibelsToGain(v(id)); };
      *lo.state=C::makeLowShelf(sr,200,0.7f,g("low")); *mid.state=C::makePeakFilter(sr,v("midf"),1,g("mid")); *hi.state=C::makeHighShelf(sr,6000,0.7f,g("high"));
      lo.process(cx); mid.process(cx); hi.process(cx);
    }
    for (int i=0;i<n;++i) {
      float l=buf.getSample(0,i), r=buf.getSample(1,i), a=jmax(std::abs(l),std::abs(r)), k=a>env?att:rel; env=a+k*(env-a);
      float red = on("Comp") ? jmax(0.f, Decibels::gainToDecibels(env)-thr)*(1-1/rat) : 0; worst=jmax(worst,red);
      for (int c=0;c<2;++c) { float x=buf.getSample(c,i)*Decibels::decibelsToGain(-red);
        if (on("Drive")) x=std::tanh(x*dr)/std::tanh(dr);
        float d=dl.popSample(c,(float)jmin(sr*60.0/bpm(),190000.0)*0.5f); dl.pushSample(c,x+d*0.35f);
        if (on("Delay")) x+=d*v("delay")*0.01f;
        buf.setSample(c,i,x); }
    }
    gr=worst;
    chorus.setMix(v("chorus")*0.01f); if (on("Chorus")) chorus.process(cx);
    Reverb::Parameters rp; rp.wetLevel=v("verb")*0.004f; rp.dryLevel=0.5f; verb.setParameters(rp); if (on("Reverb")) verb.process(cx);
    if (!byp) buf.applyGain (Decibels::decibelsToGain(v("out")));
    lim.setThreshold(v("ceil")); if (on("Limit")) lim.process(cx);
    for (int i=0;i<n;++i) { scopeOut[sp.load()]=(buf.getSample(0,i)+buf.getSample(1,i))*0.5f; sp=(sp.load()+1)%SC; }
  }
  double bpm() { if (auto* h=getPlayHead()) if (auto p=h->getPosition()) if (auto b=p->getBpm()) return jmax(30.0,*b); return 120; }
  const String getName() const override { return "Toto Tune"; }
  bool acceptsMidi() const override { return false; } bool producesMidi() const override { return false; }
  double getTailLengthSeconds() const override { return 3; }
  int getNumPrograms() override { return 1; } int getCurrentProgram() override { return 0; } void setCurrentProgram(int) override {}
  const String getProgramName(int) override { return {}; } void changeProgramName(int,const String&) override {}
  void getStateInformation (MemoryBlock& m) override { if (auto x=s.copyState().createXml()) copyXmlToBinary(*x,m); }
  void setStateInformation (const void* d,int n) override { if (auto x=getXmlFromBinary(d,n)) s.replaceState(ValueTree::fromXml(*x)); }
  bool hasEditor() const override { return true; }
  AudioProcessorEditor* createEditor() override;
};
struct Ed : AudioProcessorEditor, Timer {
  TotoProc& p; OwnedArray<Slider> sl; OwnedArray<Label> lb; OwnedArray<ToggleButton> tg;
  OwnedArray<AudioProcessorValueTreeState::SliderAttachment> sa; OwnedArray<AudioProcessorValueTreeState::ButtonAttachment> ba;
  ComboBox key, scale; std::unique_ptr<AudioProcessorValueTreeState::ComboBoxAttachment> ka, ca;
  TextEditor ai; TextButton undo {"Undo AI"}; Label reply; ValueTree before; dsp::FFT fft {11}; LookAndFeel_V4 lf;
  Ed (TotoProc& pr) : AudioProcessorEditor(pr), p(pr) {
    lf.setColour(Slider::rotarySliderFillColourId,pink); lf.setColour(Slider::thumbColourId,Colours::white); lf.setColour(ToggleButton::tickColourId,pink); setLookAndFeel(&lf);
    for (auto& k : knobs) { auto* x=sl.add(new Slider(Slider::RotaryHorizontalVerticalDrag,Slider::TextBoxBelow)); addAndMakeVisible(x);
      sa.add(new AudioProcessorValueTreeState::SliderAttachment(p.s,k.id,*x)); x->setNumDecimalPlacesToDisplay(1);
      auto* t=lb.add(new Label({},k.name)); t->setJustificationType(Justification::centred); addAndMakeVisible(t); }
    StringArray t (mods, 9); t.add("bypass");
    for (auto& m : t) { auto* b=tg.add(new ToggleButton(m=="bypass"?"ORIGINAL (A/B)":m)); addAndMakeVisible(b); ba.add(new AudioProcessorValueTreeState::ButtonAttachment(p.s,m,*b)); }
    key.addItemList(p.s.getParameter("key")->getAllValueStrings(),1); scale.addItemList(p.s.getParameter("scale")->getAllValueStrings(),1);
    ka=std::make_unique<AudioProcessorValueTreeState::ComboBoxAttachment>(p.s,"key",key); ca=std::make_unique<AudioProcessorValueTreeState::ComboBoxAttachment>(p.s,"scale",scale);
    for (Component* c : {(Component*)&key,(Component*)&scale,(Component*)&ai,(Component*)&undo,(Component*)&reply}) addAndMakeVisible(c);
    ai.setTextToShowWhenEmpty("Message Toto... (wider, darker, faster autotune)",Colours::grey); ai.onReturnKey=[this]{ command(ai.getText().toLowerCase()); };
    undo.onClick=[this]{ if (before.isValid()) p.s.replaceState(before.createCopy()); reply.setText("Reverted",dontSendNotification); };
    setSize(1000,640); startTimerHz(30);
  }
  ~Ed() override { setLookAndFeel(nullptr); }
  void set (const char* id, float val) { auto* q=p.s.getParameter(id); q->beginChangeGesture(); q->setValueNotifyingHost(q->convertTo0to1(val)); q->endChangeGesture(); }
  void command (const String& c) { // local keyword rules, not a language model
    before=p.s.copyState(); String d;
    if (c.contains("wide")) { set("Chorus",1); set("chorus",35); d<<"Chorus 35%. "; }
    if (c.contains("dark")) { set("EQ",1); set("high",-4); set("low",2); d<<"High -4 dB, Low +2 dB. "; }
    if (c.contains("fast")) { set("Tune",1); set("speed",3); set("amount",100); d<<"Tune 3 ms, 100%. "; }
    reply.setText(d.isEmpty()?"Try: wider, darker, faster":d,dontSendNotification);
  }
  void resized() override {
    for (int i=0;i<tg.size();++i) tg[i]->setBounds(830,75+i*30,150,28);
    for (int i=0;i<sl.size();++i) { int x=20+(i%8)*100, y=370+(i/8)*105; lb[i]->setBounds(x,y,95,18); sl[i]->setBounds(x,y+18,95,82); }
    key.setBounds(830,390,70,28); scale.setBounds(905,390,75,28);
    ai.setBounds(20,590,520,32); undo.setBounds(550,590,90,32); reply.setBounds(650,590,330,32);
  }
  void paint (Graphics& g) override {
    g.fillAll(Colour(0xff09080d)); g.setColour(panel);
    for (auto r : {Rectangle<int>(20,60,790,300), Rectangle<int>(825,60,160,320)}) g.fillRoundedRectangle(r.toFloat(),12);
    g.setColour(pink); g.setFont(FontOptions(30,Font::bold|Font::italic)); g.drawText("Toto Tune",24,14,250,36,Justification::left);
    float in[SC], out[2*SC] {}; int s0=p.sp; for (int i=0;i<SC;++i) { in[i]=p.scopeIn[(s0+i)%SC]; out[i]=p.scopeOut[(s0+i)%SC]; }
    auto wave=[&](const float* d, int y, Colour c){ Path q; for (int i=0;i<SC;i+=4) { float x=30+i*380.f/SC, yy=y-jlimit(-1.f,1.f,d[i])*45; i?q.lineTo(x,yy):q.startNewSubPath(x,yy);} g.setColour(c); g.strokePath(q,PathStrokeType(1)); };
    wave(in,120,Colours::grey); wave(out,220,pink);
    for (int i=0;i<SC;++i) out[i]*=0.5f-0.5f*std::cos(MathConstants<float>::twoPi*i/SC);
    fft.performFrequencyOnlyForwardTransform(out);
    Path spec, eq; const bool eqOn=p.v("EQ")>0.5f;
    using C=dsp::IIR::Coefficients<float>; auto gn=[&](const char* id){ return Decibels::decibelsToGain(p.v(id)); };
    auto a=C::makeLowShelf(p.sr,200,0.7f,gn("low")), b=C::makePeakFilter(p.sr,p.v("midf"),1,gn("mid")), c=C::makeHighShelf(p.sr,6000,0.7f,gn("high"));
    for (int i=0;i<=370;++i) { double f=20*std::pow(1000.0,i/370.0); float m=out[jlimit(0,SC/2,(int)(f*SC/p.sr))];
      float ys=340-jlimit(0.f,1.f,(Decibels::gainToDecibels(m/(SC/4))+80)/80)*260;
      float ye=210-(float)(eqOn?Decibels::gainToDecibels(a->getMagnitudeForFrequency(f,p.sr)*b->getMagnitudeForFrequency(f,p.sr)*c->getMagnitudeForFrequency(f,p.sr)):0)*6;
      float x=430+(float)i; if (!i) { spec.startNewSubPath(x,ys); eq.startNewSubPath(x,ye);} else { spec.lineTo(x,ys); eq.lineTo(x,ye);} }
    g.setColour(pink.withAlpha(0.5f)); g.strokePath(spec,PathStrokeType(1)); g.setColour(Colours::white); g.strokePath(eq,PathStrokeType(2));
    auto nm=[](float f){ return f>0 ? MidiMessage::getMidiNoteName(roundToInt(69+12*std::log2(f/440)),true,true,4) : String("--"); };
    g.setFont(FontOptions(18)); g.drawText("Sung: "+nm(p.hz)+" ("+String(p.hz.load(),1)+" Hz)   Tuned to: "+nm(p.goal),30,280,390,24,Justification::left);
    g.drawText("Comp GR: "+String(p.gr.load(),1)+" dB",30,310,390,24,Justification::left);
    g.setColour(pink); g.fillRect(30.f,340.f,jmin(380.f,p.gr.load()*19),8.f);
  }
  void timerCallback() override { repaint(); }
};
AudioProcessorEditor* TotoProc::createEditor() { return new Ed(*this); }
AudioProcessor* JUCE_CALLTYPE createPluginFilter() { return new TotoProc(); }

#include <juce_audio_utils/juce_audio_utils.h>
#include <juce_dsp/juce_dsp.h>
#include "BinaryData.h"
#include "Voice.h"

using APVTS = juce::AudioProcessorValueTreeState;

static APVTS::ParameterLayout layout()
{
    using F = juce::AudioParameterFloat;
    auto pid = [] (const char* s) { return juce::ParameterID { s, 1 }; };
    APVTS::ParameterLayout p;
    p.add (std::make_unique<F> (pid ("pitch"),   "Pitch",   juce::NormalisableRange<float> (-12, 12, 0.01f), 0.0f));
    p.add (std::make_unique<F> (pid ("formant"), "Formant", juce::NormalisableRange<float> (-12, 12, 0.01f), 0.0f));
    p.add (std::make_unique<F> (pid ("drive"),   "Drive",   juce::NormalisableRange<float> (0, 1), 0.0f));
    p.add (std::make_unique<F> (pid ("mix"),     "Mix",     juce::NormalisableRange<float> (0, 1), 1.0f));
    p.add (std::make_unique<juce::AudioParameterChoice> (pid ("mode"), "Mode", juce::StringArray { "Transpose", "Quantize", "Robot" }, 0));
    p.add (std::make_unique<juce::AudioParameterBool> (pid ("link"), "Link", false));
    return p;
}

class Jugo : public juce::AudioProcessor
{
public:
    APVTS state { *this, nullptr, "JUGO", layout() };
    std::atomic<float> level { 0 };

    Jugo() : AudioProcessor (BusesProperties().withInput ("Input", juce::AudioChannelSet::stereo(), true)
                                              .withOutput ("Output", juce::AudioChannelSet::stereo(), true)) {}

    bool isBusesLayoutSupported (const BusesLayout& b) const override
    {
        const auto o = b.getMainOutputChannelSet();
        return o == b.getMainInputChannelSet() && (o == juce::AudioChannelSet::mono() || o == juce::AudioChannelSet::stereo());
    }

    void prepareToPlay (double sr, int block) override
    {
        voice.prepare (sr);
        over.initProcessing ((size_t) block);
        over.reset();
        const int total = voice.latency + (int) over.getLatencyInSamples();
        setLatencySamples (total);   // FL Studio lo compensa solo (PDC)
        dryLine.prepare ({ sr, (juce::uint32) block, 2 });
        dryLine.setMaximumDelayInSamples (total + 1);
        dryLine.setDelay ((float) total);
        wet.setSize (2, block);
        for (auto* s : { &pitch, &formant, &drive, &mix }) s->reset (sr, 0.03);
        held.clear(); dcX[0] = dcX[1] = dcY[0] = dcY[1] = 0;
    }
    void releaseResources() override {}

    void processBlock (juce::AudioBuffer<float>& buf, juce::MidiBuffer& midi) override
    {
        juce::ScopedNoDenormals nd;
        for (const auto m : midi)
        {
            const auto msg = m.getMessage();
            if (msg.isNoteOn())       { held.removeFirstMatchingValue (msg.getNoteNumber()); held.add (msg.getNoteNumber()); }
            else if (msg.isNoteOff())   held.removeFirstMatchingValue (msg.getNoteNumber());
            else if (msg.isAllNotesOff() || msg.isAllSoundOff()) held.clear();
        }
        const int note = held.isEmpty() ? -1 : held.getLast();
        auto v = [this] (const char* id) { return state.getRawParameterValue (id)->load(); };
        const auto mode = (VoiceShifter::Mode) (int) v ("mode");
        const bool link = v ("link") > 0.5f;
        pitch.setTargetValue (v ("pitch")); formant.setTargetValue (v ("formant"));
        drive.setTargetValue (v ("drive")); mix.setTargetValue (v ("mix"));

        const int chans = buf.getNumChannels(), max = wet.getNumSamples();
        // FL Studio puede enviar bloques de tamaño variable
        for (int start = 0; start < buf.getNumSamples(); start += max)
        {
            const int len = juce::jmin (max, buf.getNumSamples() - start);
            for (int i = 0; i < len; ++i)
            {
                float l = buf.getSample (0, start + i), r = buf.getSample (chans - 1, start + i);
                const float p = pitch.getNextValue(), fm = formant.getNextValue();
                const float shift = link && mode != VoiceShifter::Robot ? juce::jlimit (-12.0f, 12.0f, fm + p) : fm;
                voice.process (l, r, mode, p, shift, note);
                wet.setSample (0, i, l); wet.setSample (1, i, r);
            }
            juce::dsp::AudioBlock<float> block (wet.getArrayOfWritePointers(), 2, (size_t) len);
            auto up = over.processSamplesUp (block);
            const float dr = drive.skip (len);
            const float gain = 1.0f + 15.0f * dr * dr, bias = 0.2f * dr;
            const float norm = 1.0f / std::pow (gain, 0.6f);
            for (size_t c = 0; c < 2; ++c)
                for (size_t i = 0; i < up.getNumSamples(); ++i)
                {
                    float& x = up.getChannelPointer (c)[i];
                    const float sat = (std::tanh (gain * x + bias) - std::tanh (bias)) * norm;
                    x += juce::jmin (1.0f, dr * 5.0f) * (sat - x);
                }
            over.processSamplesDown (block);

            for (int i = 0; i < len; ++i)
            {
                const float m = mix.getNextValue();
                for (int c = 0; c < chans; ++c)
                {
                    const float x = wet.getSample (c, i);
                    dcY[c] = x - dcX[c] + 0.999f * dcY[c]; dcX[c] = x;
                    dryLine.pushSample (c, buf.getSample (c, start + i));
                    const float dry = dryLine.popSample (c);
                    buf.setSample (c, start + i, dry + m * (dcY[c] - dry));
                }
            }
        }
        level = buf.getMagnitude (0, buf.getNumSamples());
    }

    juce::AudioProcessorEditor* createEditor() override;
    bool hasEditor() const override { return true; }
    const juce::String getName() const override { return "Jugo"; }
    bool acceptsMidi() const override { return true; }
    bool producesMidi() const override { return false; }
    double getTailLengthSeconds() const override { return 0.1; }
    int getNumPrograms() override { return 1; }
    int getCurrentProgram() override { return 0; }
    void setCurrentProgram (int) override {}
    const juce::String getProgramName (int) override { return "Default"; }
    void changeProgramName (int, const juce::String&) override {}
    void getStateInformation (juce::MemoryBlock& d) override
    {
        if (auto xml = state.copyState().createXml()) copyXmlToBinary (*xml, d);
    }
    void setStateInformation (const void* data, int size) override
    {
        if (auto xml = getXmlFromBinary (data, size))
            if (xml->hasTagName (state.state.getType())) state.replaceState (juce::ValueTree::fromXml (*xml));
    }

private:
    VoiceShifter voice;
    juce::dsp::Oversampling<float> over { 2, 1, juce::dsp::Oversampling<float>::filterHalfBandPolyphaseIIR, true, true };
    juce::dsp::DelayLine<float, juce::dsp::DelayLineInterpolationTypes::None> dryLine;
    juce::AudioBuffer<float> wet;
    juce::SmoothedValue<float> pitch, formant, drive, mix;
    juce::Array<int> held;
    float dcX[2] {}, dcY[2] {};
};

// ---------- Interfaz a grafito ----------
static const juce::Colour ink (0xff3d3739), paper (0xffcbc0bc), graphite (0xff5a5254);

static juce::Font pencil (float size) { return juce::Font (juce::FontOptions ("Ink Free", size, juce::Font::bold)); }

// Trazos diagonales cruzados, como el sombreado del vestido
static void hatch (juce::Graphics& g, const juce::Path& shape, float gap, float alpha)
{
    juce::Graphics::ScopedSaveState save (g);
    g.reduceClipRegion (shape);
    const auto r = shape.getBounds();
    juce::Random rnd (11);
    g.setColour (ink.withAlpha (alpha));
    for (float d = -r.getHeight(); d < r.getWidth(); d += gap)
    {
        g.drawLine (r.getX() + d + rnd.nextFloat() * 2, r.getBottom(), r.getX() + d + r.getHeight(), r.getY() + rnd.nextFloat() * 2, 1.0f);
        g.drawLine (r.getX() + d, r.getY(), r.getX() + d + r.getHeight() + rnd.nextFloat() * 3, r.getBottom(), 0.6f);
    }
}

// Contorno repasado varias veces con pulso irregular
static void sketch (juce::Graphics& g, const juce::Path& shape, int seed)
{
    juce::Random rnd (seed);
    for (int pass = 0; pass < 3; ++pass)
    {
        juce::Path p;
        const float len = shape.getLength();
        for (float d = 0; d <= len; d += 9.0f)
        {
            const auto pt = shape.getPointAlongPath (d) + juce::Point<float> (rnd.nextFloat() * 2.4f - 1.2f, rnd.nextFloat() * 2.4f - 1.2f);
            if (d == 0) p.startNewSubPath (pt); else p.lineTo (pt);
        }
        p.closeSubPath();
        g.setColour (ink.withAlpha (pass == 0 ? 0.85f : 0.4f));
        g.strokePath (p, juce::PathStrokeType (pass == 0 ? 1.8f : 0.9f));
    }
}

// Rótulos de cómic sombreados a lápiz; las letras tiemblan si t avanza
static void lettering (juce::Graphics& g, const juce::String& text, float cx, float y, float size, float t)
{
    const auto font = pencil (size);
    float total = 0;
    for (int i = 0; i < text.length(); ++i) total += juce::GlyphArrangement::getStringWidth (font, text.substring (i, i + 1)) + 1;
    float x = cx - total * 0.5f;
    for (int i = 0; i < text.length(); ++i)
    {
        const auto ch = text.substring (i, i + 1);
        juce::GlyphArrangement ga; ga.addLineOfText (font, ch, x, y + (t > 0 ? std::sin (t * 3.0f + i * 0.7f) * 2.0f : 0.0f));
        juce::Path p; ga.createPath (p);
        g.setColour (ink.withAlpha (0.45f)); g.fillPath (p, juce::AffineTransform::translation (2.5f, 2.5f));
        g.setColour (graphite); g.fillPath (p);
        hatch (g, p, 3.5f, 0.8f);
        g.setColour (ink); g.strokePath (p, juce::PathStrokeType (size > 40 ? 1.8f : 1.0f));
        x += juce::GlyphArrangement::getStringWidth (font, ch) + 1;
    }
}

struct SketchLook : juce::LookAndFeel_V4
{
    juce::Font getLabelFont (juce::Label&) override { return pencil (17); }

    void drawRotarySlider (juce::Graphics& g, int x, int y, int w, int h, float pos, float a0, float a1, juce::Slider&) override
    {
        auto r = juce::Rectangle<int> (x, y, w, h).toFloat();
        const float d = juce::jmin (r.getWidth(), r.getHeight()) - 8;
        r = r.withSizeKeepingCentre (d, d);
        const auto c = r.getCentre();
        const float a = a0 + pos * (a1 - a0);
        juce::Path outer, inner, arc;
        outer.addEllipse (r); inner.addEllipse (r.reduced (d * 0.17f));
        arc.addPieSegment (r.reduced (2), a0, a, 0.68f);
        g.setColour (paper); g.fillPath (outer);
        hatch (g, outer, 7.0f, 0.18f);
        g.setColour (graphite); g.fillPath (arc);
        hatch (g, arc, 3.0f, 0.9f);
        g.setColour (paper.brighter (0.15f)); g.fillPath (inner);
        sketch (g, outer, 3); sketch (g, inner, 9);
        g.setColour (ink);
        g.drawLine ({ c.getPointOnCircumference (d * 0.05f, a), c.getPointOnCircumference (d * 0.3f, a) }, 4.0f);
    }
    void drawButtonBackground (juce::Graphics& g, juce::Button& b, const juce::Colour&, bool over, bool down) override
    {
        juce::Path p;
        p.addRoundedRectangle (b.getLocalBounds().toFloat().reduced (4).translated (0, down ? 2.0f : 0.0f), 10);
        const bool on = b.getToggleState();
        g.setColour (on ? graphite : paper); g.fillPath (p);
        hatch (g, p, on ? 3.0f : 8.0f, on ? 0.9f : over ? 0.4f : 0.18f);
        sketch (g, p, b.getName().hashCode());
    }
    void drawButtonText (juce::Graphics& g, juce::TextButton& b, bool, bool down) override
    {
        g.setColour (b.getToggleState() ? juce::Colour (0xfff1e9e6) : ink); g.setFont (pencil (20));
        g.drawText (b.getButtonText(), b.getLocalBounds().translated (0, down ? 2 : 0), juce::Justification::centred);
    }
};

static float ramp (float a, float b, float x)   // 0 en a, 1 en b, transición suave
{
    const float t = juce::jlimit (0.0f, 1.0f, (x - a) / (b - a));
    return t * t * (3 - 2 * t);
}

// Lienzo fijo de 960 x 700: arriba el dibujo entero, abajo los controles
class Canvas : public juce::Component, private juce::Timer
{
public:
    explicit Canvas (Jugo& p) : jugo (p)
    {
        const char* ids[] = { "pitch", "formant", "drive", "mix" };
        const int xs[] = { 25, 165, 440, 575 };
        for (int i = 0; i < 4; ++i)
        {
            auto& s = knobs[i];
            s.setSliderStyle (juce::Slider::RotaryHorizontalVerticalDrag);
            s.setTextBoxStyle (juce::Slider::TextBoxBelow, false, 90, 22);
            s.setColour (juce::Slider::textBoxTextColourId, ink);
            s.setColour (juce::Slider::textBoxOutlineColourId, juce::Colours::transparentBlack);
            addAndMakeVisible (s); s.setBounds (xs[i], 578, 120, 118);
            attach[i] = std::make_unique<APVTS::SliderAttachment> (p.state, ids[i], s);
            s.setDoubleClickReturnValue (true, i == 3 ? 1.0 : 0.0);
            s.textFromValueFunction = [i] (double v) { return i < 2 ? juce::String (v, 2) + " st" : juce::String (juce::roundToInt (v * 100)) + " %"; };
            s.valueFromTextFunction = [i] (const juce::String& t) { return t.getDoubleValue() / (i < 2 ? 1.0 : 100.0); };
            s.updateText();
        }
        const char* names[] = { "Transpose", "Quantize", "Robot" };
        for (int i = 0; i < 3; ++i)
        {
            auto& b = modes[i];
            b.setButtonText (names[i]); b.setName (names[i]);
            addAndMakeVisible (b); b.setBounds (745, 550 + i * 47, 180, 45);
            b.onClick = [this, i] { auto* m = jugo.state.getParameter ("mode"); m->setValueNotifyingHost (m->convertTo0to1 ((float) i)); };
        }
        link.setButtonText ("Link"); link.setName ("Link"); link.setClickingTogglesState (true);
        addAndMakeVisible (link); link.setBounds (320, 610, 90, 44);
        linkAttach = std::make_unique<APVTS::ButtonAttachment> (p.state, "link", link);
        setSize (960, 700);
        warp();
        startTimerHz (30);
    }

    void paint (juce::Graphics& g) override
    {
        g.fillAll (paper);
        g.setColour (ink.withAlpha (0.16f));
        for (int x = 0; x < 960; x += 29) g.drawVerticalLine (x, 540.0f, 700.0f);
        for (int y = 540; y < 700; y += 29) g.drawHorizontalLine (y, 0.0f, 960.0f);

        g.drawImage (art, juce::Rectangle<float> (0, 0, 960, 540));
        g.drawImage (patch, juce::Rectangle<float> (350, 0, 360, 540));

        if (std::fmod (t, 4.0f) < 0.14f)
            for (auto eye : { juce::Point<float> (509, 160), juce::Point<float> (569, 169) })
            {
                eye += offset (eye.x, eye.y);
                g.setColour (juce::Colour (0xffbfb3af));
                g.fillEllipse (eye.x - 20, eye.y - 9, 40, 18);
                juce::Path lid; lid.startNewSubPath (eye.x - 19, eye.y); lid.quadraticTo (eye.x, eye.y + 9, eye.x + 19, eye.y);
                g.setColour (ink); g.strokePath (lid, juce::PathStrokeType (2.5f));
            }

        juce::Path frame;
        frame.addRectangle (6.0f, 545.0f, 948.0f, 149.0f);
        sketch (g, frame, 21);

        lettering (g, "Jugo", 825, 100, 84, t);
        lettering (g, "Pitch", 85, 576, 28, 0);
        lettering (g, "Formant", 225, 576, 28, 0);
        lettering (g, "Drive", 500, 576, 28, 0);
        lettering (g, "Mix", 635, 576, 28, 0);
        lettering (g, juce::String::fromUTF8 ("Alejandro Feijo\xc3\xb3"), 815, 520, 32, t);
    }

private:
    // Cuánto se desplaza cada punto del dibujo: todo suave, sin capas ni cortes
    juce::Point<float> offset (float x, float y) const
    {
        const float ex = (x - 525) / 120, ey = (y - 165) / 140;
        const float head = ramp (1.45f, 1.0f, std::sqrt (ex * ex + ey * ey)) * ramp (290, 235, y);
        const float body = ramp (170, 80, std::abs (x - 525)) * ramp (20, 120, y) * ramp (540, 400, y);
        const float a = head * (std::sin (t * 1.1f) * 0.02f + env * 0.03f * std::sin (t * 8));
        return { -a * (y - 275) + body * std::sin (t * 0.9f) * 2.0f,
                  a * (x - 511) - body * (std::sin (t * 1.8f) * 1.6f + env * 2.0f * std::sin (t * 7)) };
    }

    void warp()
    {
        const juce::Image::BitmapData src (art, juce::Image::BitmapData::readOnly);
        juce::Image::BitmapData dst (patch, juce::Image::BitmapData::writeOnly);
        const float k = 1.5f;   // el dibujo está guardado a 1440 x 810
        for (int j = 0; j < patch.getHeight(); ++j)
            for (int i = 0; i < patch.getWidth(); ++i)
            {
                const auto o = offset (350 + i / k, j / k);
                const float sx = juce::jlimit (0.0f, (float) src.width - 2,  350 * k + i - o.x * k);
                const float sy = juce::jlimit (0.0f, (float) src.height - 2, j - o.y * k);
                const int x = (int) sx, y = (int) sy;
                const auto top = src.getPixelColour (x, y).interpolatedWith (src.getPixelColour (x + 1, y), sx - x);
                const auto bot = src.getPixelColour (x, y + 1).interpolatedWith (src.getPixelColour (x + 1, y + 1), sx - x);
                dst.setPixelColour (i, j, top.interpolatedWith (bot, sy - y));
            }
    }

    void timerCallback() override
    {
        t += 1.0f / 30.0f;
        env += 0.3f * (juce::jmin (1.0f, jugo.level.load() * 2.0f) - env);
        const int mode = (int) jugo.state.getRawParameterValue ("mode")->load();
        for (int i = 0; i < 3; ++i) modes[i].setToggleState (i == mode, juce::dontSendNotification);
        warp();
        repaint();
    }

    Jugo& jugo;
    juce::Image art = juce::SoftwareImageType().convert (juce::ImageCache::getFromMemory (BinaryData::drawing_png, BinaryData::drawing_pngSize));
    juce::Image patch { juce::Image::RGB, 540, 810, true, juce::SoftwareImageType() };
    juce::Slider knobs[4];
    juce::TextButton modes[3], link;
    std::unique_ptr<APVTS::SliderAttachment> attach[4];
    std::unique_ptr<APVTS::ButtonAttachment> linkAttach;
    float t = 0, env = 0;
};

// Ventana redimensionable: escala todo el lienzo, así nunca se corta
class Editor : public juce::AudioProcessorEditor
{
public:
    explicit Editor (Jugo& p) : AudioProcessorEditor (p), jugo (p), canvas (p)
    {
        setLookAndFeel (&look);
        addAndMakeVisible (canvas);
        const int w = juce::jlimit (640, 1440, (int) p.state.state.getProperty ("width", 816));
        setResizable (true, true);
        setResizeLimits (640, 467, 1440, 1050);
        getConstrainer()->setFixedAspectRatio (960.0 / 700.0);
        setSize (w, juce::roundToInt (w * 700.0 / 960.0));
    }
    ~Editor() override { setLookAndFeel (nullptr); }

    void resized() override
    {
        canvas.setTransform (juce::AffineTransform::scale ((float) getWidth() / 960.0f));
        jugo.state.state.setProperty ("width", getWidth(), nullptr);
    }

private:
    Jugo& jugo;
    SketchLook look;
    Canvas canvas;
};

juce::AudioProcessorEditor* Jugo::createEditor() { return new Editor (*this); }
juce::AudioProcessor* JUCE_CALLTYPE createPluginFilter() { return new Jugo(); }

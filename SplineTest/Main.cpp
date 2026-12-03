# include <Siv3D.hpp> // Siv3D v0.6.16

//=============================================================================
// Kritaのパス描画（KisPainter::paintPainterPath → paintBezierCurve → paintLine
// → paintAt）をOpenSiv3Dで再現する
// スプラインはCatmull-Romを3次ベジェ列（MoveTo + CurveTo...）に変換し
// KritaのQPainterPathと同じ形で処理する。
//=============================================================================

namespace krita
{
	// kis_painter.cc / kis_paintop.cc
	constexpr double BEZIER_FLATNESS_THRESHOLD = 0.5;

	// kis_distance_information.cpp
	constexpr double MIN_DISTANCE_SPACING = 0.5;

	// QPainterPathのCurveTo 1 本分
	struct CubicSegment
	{
		Vec2 p0, c1, c2, p1;
	};

	// LineEquation::Through(p, q).absDistance(x)
	// p == q のときEigen::Hyperplaneの法線はNaNになる
	inline double LineAbsDistance(const Vec2& p, const Vec2& q, const Vec2& x)
	{
		const Vec2 dir = (q - p);
		const double len = dir.length();
		if (len == 0.0)
		{
			return std::numeric_limits<double>::quiet_NaN();
		}
		const Vec2 normal{ -dir.y / len, dir.x / len };
		return Abs(normal.dot(x - p));
	}

	// ブラシの設定（自動ブラシ・円形）
	struct BrushSettings
	{
		double diameter = 16.0;

		// Kritaの Brush Tip「Spacing」
		double spacing = 0.1;

		bool autoSpacing = false;

		double autoSpacingCoeff = 1.0;

		// Kritaの「Fade」(1.0 = 硬いエッジ)
		double hardness = 1.0;

		// KisMaskGeneratorのSoftness（自動ブラシのデフォルト 1.0）
		double softness = 1.0;

		bool antialiasEdges = true;
	};

	// KisSpacingInformation相当（等方的・距離ベースのみ）
	struct SpacingInformation
	{
		double distanceSpacing = 0.0;
	};

	// KisDistanceInformation 相当
	struct DistanceInformation
	{
		double accumDistance = 0.0;

		// デフォルト構築のKisSpacingInformation（間隔 0 → MIN_DISTANCE_SPACING で 0.5px）
		SpacingInformation spacing;

		void resetAccumulators()
		{
			accumDistance = 0.0;
		}

		// getNextPointPositionIsotropic()
		double getNextPointPosition(const Vec2& start, const Vec2& end)
		{
			const double distance = accumDistance;
			const double spacingValue = Max(MIN_DISTANCE_SPACING, spacing.distanceSpacing);

			if (start == end)
			{
				return -1.0;
			}

			const double dragVecLength = (end - start).length();
			const double nextPointDistance = (spacingValue - distance);

			double t;

			if (nextPointDistance <= 0.0)
			{
				resetAccumulators();
				t = 0.0;
			}
			else if (nextPointDistance <= dragVecLength)
			{
				t = (nextPointDistance / dragVecLength);
				resetAccumulators();
			}
			else
			{
				t = -1.0;
				accumDistance += dragVecLength;
			}

			return t;
		}

		// registerPaintedDab()
		void registerPaintedDab(const SpacingInformation& newSpacing)
		{
			spacing = newSpacing;
		}
	};

	// 8bit 演算（KoColorSpaceMaths / Arithmeticのquint8 版）
	inline uint8 Mul(uint32 a, uint32 b)
	{
		const uint32 c = (a * b + 0x80u);
		return static_cast<uint8>(((c >> 8) + c) >> 8);
	}

	inline uint8 Lerp(uint8 a, uint8 b, uint8 alpha)
	{
		int32 c = ((static_cast<int32>(b) - static_cast<int32>(a)) * alpha + 0x80);
		c = (((c >> 8) + c) >> 8);
		return static_cast<uint8>(a + c);
	}

	// KisCircleMaskGenerator::valueAt()（255 = 透明, 0 = 不透明）
	class CircleMaskGenerator
	{
	public:

		explicit CircleMaskGenerator(const BrushSettings& s)
			: m_antialiasEdges{ s.antialiasEdges }
		{
			const double w = s.diameter;
			const double fade = s.hardness;
			const double safeSoftnessCoeff = (1.0 / Max(0.01, s.softness));

			m_xcoef = (2.0 / w);
			const double xfadecoef = ((Abs(fade) < 1e-12) ? 1.0 : (2.0 / (fade * w)));
			m_transformedFade = (xfadecoef * safeSoftnessCoeff);
		}

		[[nodiscard]]
		uint8 valueAt(double x, double y) const
		{
			double xr = x;
			double yr = Abs(y);

			const double n = ((xr * m_xcoef) * (xr * m_xcoef) + (yr * m_xcoef) * (yr * m_xcoef));

			if (n > 1.0)
			{
				return 255;
			}

			// 境界のアンチエイリアスのために +1.0 する
			if (m_antialiasEdges)
			{
				xr = (Abs(xr) + 1.0);
				yr = (Abs(yr) + 1.0);
			}

			const double nf = ((xr * m_transformedFade) * (xr * m_transformedFade) + (yr * m_transformedFade) * (yr * m_transformedFade));

			if (nf < 1.0)
			{
				return 0;
			}

			// qreal → quint8 の暗黙変換（切り捨て）
			return static_cast<uint8>(255 * n * (nf - 1.0) / (nf - n));
		}

	private:

		double m_xcoef = 1.0;

		double m_transformedFade = 1.0;

		bool m_antialiasEdges = true;
	};

	// ストローク1本分の描画を担当する KisPainter + KisBrushOp
	class PathPainter
	{
	public:

		PathPainter(Grid<uint8>& strokeAlpha, const BrushSettings& settings)
			: m_strokeAlpha{ strokeAlpha }
			, m_settings{ settings }
			, m_mask{ settings } {}

		// KisPainter::paintPainterPath()（MoveTo + CurveTo の列）
		void paintPath(const Array<CubicSegment>& segments)
		{
			// パス全体で1つのKisDistanceInformation を共有する
			DistanceInformation saveDist;

			for (const auto& seg : segments)
			{
				paintBezierCurve(seg.p0, seg.c1, seg.c2, seg.p1, saveDist);
			}
		}

		[[nodiscard]]
		const Array<Vec2>& dabs() const noexcept
		{
			return m_dabs;
		}

		[[nodiscard]]
		const Array<Line>& flatLines() const noexcept
		{
			return m_flatLines;
		}

	private:

		Grid<uint8>& m_strokeAlpha;

		BrushSettings m_settings;

		CircleMaskGenerator m_mask;

		Array<Vec2> m_dabs;

		Array<Line> m_flatLines;

		// KisPaintOp::paintBezierCurve()（中点再帰分割）
		void paintBezierCurve(const Vec2& pos1, const Vec2& control1, const Vec2& control2, const Vec2& pos2, DistanceInformation& currentDistance)
		{
			const double d1 = LineAbsDistance(pos1, pos2, control1);
			const double d2 = LineAbsDistance(pos1, pos2, control2);

			if (((d1 < BEZIER_FLATNESS_THRESHOLD) && (d2 < BEZIER_FLATNESS_THRESHOLD))
				|| std::isnan(d1) || std::isnan(d2))
			{
				paintLine(pos1, pos2, currentDistance);
			}
			else
			{
				// Midpoint subdivision. See Foley & Van Dam Computer Graphics P.508
				const Vec2 l2 = (pos1 + control1) / 2;
				const Vec2 h = (control1 + control2) / 2;
				const Vec2 l3 = (l2 + h) / 2;
				const Vec2 r3 = (control2 + pos2) / 2;
				const Vec2 r2 = (h + r3) / 2;
				const Vec2 l4 = (l3 + r2) / 2;

				paintBezierCurve(pos1, l2, l3, l4, currentDistance);
				paintBezierCurve(l4, r2, r3, pos2, currentDistance);
			}
		}

		// KisPaintOpUtils::paintLine()
		void paintLine(const Vec2& pi1, const Vec2& pi2, DistanceInformation& currentDistance)
		{
			m_flatLines.emplace_back(pi1, pi2);

			const Vec2 end = pi2;
			Vec2 pi = pi1;
			double t = 0.0;

			while ((t = currentDistance.getNextPointPosition(pi, end)) >= 0.0)
			{
				// KisPaintInformation::mix(t, pi, pi2)
				pi = pi.lerp(pi2, t);

				// pi.paintAt(op, currentDistance)
				const SpacingInformation spacing = paintAt(pi);
				currentDistance.registerPaintedDab(spacing);
			}
		}

		// KisBrushOp::paintAt()：ダブを1つ押して次の間隔を返す
		SpacingInformation paintAt(const Vec2& pos)
		{
			m_dabs << pos;
			stampDab(pos);
			return effectiveSpacing();
		}

		// KisPaintOpPluginUtils::effectiveSpacing() 等方的の場合
		[[nodiscard]]
		SpacingInformation effectiveSpacing() const
		{
			double significantDimension = m_settings.diameter;

			if (m_settings.autoSpacing)
			{
				// KisPaintOpUtils::calcAutoSpacing()
				const double value = significantDimension;
				significantDimension = (m_settings.autoSpacingCoeff * ((value < 1.0) ? value : std::sqrt(value)));
			}
			else
			{
				significantDimension *= m_settings.spacing;
			}

			return{ significantDimension };
		}

		// 円形マスクを生成して、ストローク用の一時レイヤーへ ALPHA_DARKEN で合成する
		// KritaのWash モード = 間接描画。Opacity = Flow = 1.0
		void stampDab(const Vec2& pos)
		{
			const double r = (m_settings.diameter * 0.5 + 1.0);
			const int32 x0 = Max(0, static_cast<int32>(Math::Floor(pos.x - r)));
			const int32 y0 = Max(0, static_cast<int32>(Math::Floor(pos.y - r)));
			const int32 x1 = Min(static_cast<int32>(m_strokeAlpha.width()) - 1, static_cast<int32>(Math::Ceil(pos.x + r)));
			const int32 y1 = Min(static_cast<int32>(m_strokeAlpha.height()) - 1, static_cast<int32>(Math::Ceil(pos.y + r)));

			constexpr uint8 opacity = 255;

			for (int32 y = y0; y <= y1; ++y)
			{
				for (int32 x = x0; x <= x1; ++x)
				{
					// ピクセル中心でサンプリング
					const double mx = ((x + 0.5) - pos.x);
					const double my = ((y + 0.5) - pos.y);

					const uint8 maskAlpha = static_cast<uint8>(255 - m_mask.valueAt(mx, my));

					if (maskAlpha == 0)
					{
						continue;
					}

					// KoCompositeOpAlphaDarken（flow = 1.0 の場合）
					uint8& dstAlpha = m_strokeAlpha[y][x];

					if (opacity > dstAlpha)
					{
						dstAlpha = Lerp(dstAlpha, opacity, maskAlpha);
					}
				}
			}
		}
	};

	// 一時レイヤー（単色 paintColor + アルファ）をCOMPOSITE_OVERでキャンバスへ合成する
	inline void MergeStroke(Image& canvas, const Grid<uint8>& strokeAlpha, const Color& paintColor)
	{
		for (int32 y = 0; y < canvas.height(); ++y)
		{
			for (int32 x = 0; x < canvas.width(); ++x)
			{
				const uint8 a = strokeAlpha[y][x];

				if (a == 0)
				{
					continue;
				}

				Color& dst = canvas[y][x];
				dst.r = Lerp(dst.r, paintColor.r, a);
				dst.g = Lerp(dst.g, paintColor.g, a);
				dst.b = Lerp(dst.b, paintColor.b, a);
			}
		}
	}
}

// クリックした通過点を通るCatmull-Rom スプラインを3次ベジェ列に変換
Array<krita::CubicSegment> ToBezierSegments(const Array<Vec2>& points)
{
	Array<krita::CubicSegment> segments;

	if (points.size() < 2)
	{
		return segments;
	}

	const size_t n = points.size();

	for (size_t i = 0; i < (n - 1); ++i)
	{
		const Vec2& p0 = points[(i == 0) ? 0 : (i - 1)];
		const Vec2& p1 = points[i];
		const Vec2& p2 = points[i + 1];
		const Vec2& p3 = points[Min(i + 2, n - 1)];

		segments.push_back({ p1, (p1 + (p2 - p0) / 6.0), (p2 - (p3 - p1) / 6.0), p2 });
	}

	return segments;
}

void Main()
{
	Window::Resize(1600, 900);
	Scene::SetBackground(ColorF{ 0.8, 0.8, 0.9 });

	const Size canvasSize{ 1280, 900 };

	// キャンバスを表示する領域
	const Rect viewRect{ 0, 0, 1280, 900 };

	Image canvas{ canvasSize, Palette::White };
	DynamicTexture canvasTexture{ canvas };

	krita::BrushSettings settings;
	HSV paintHSV{ Palette::Orange };

	Array<Vec2> points;

	// 直前のストロークのデバッグ情報
	Array<Vec2> lastDabs;
	Array<Line> lastFlatLines;

	bool showDabs = false;
	bool showPixelGrid = true;

	// 表示変換：screen = canvas * zoom + offset
	double zoom = 1.0;
	Vec2 offset{ 0, 0 };
	constexpr double MinZoom = 0.25;
	constexpr double MaxZoom = 64.0;

	// Size の数値入力
	constexpr double MinSize = 0.5;
	constexpr double MaxSize = 50.0;
	TextEditState sizeText;

	const Font font{ 16 };

	while (System::Update())
	{
		const bool mouseOverView = viewRect.mouseOver();

		// テキスト入力中はキャンバス操作とショートカットを無効にする
		const bool typing = sizeText.active;

		// ---- 表示操作 ----
		if (mouseOverView)
		{
			if (const double wheel = Mouse::Wheel(); wheel != 0.0)
			{
				const double newZoom = Clamp(zoom * Math::Pow(1.25, -wheel), MinZoom, MaxZoom);
				const Vec2 cursor = Cursor::PosF();
				offset = cursor - (cursor - offset) * (newZoom / zoom);
				zoom = newZoom;
			}
		}

		if ((MouseR.pressed() || MouseM.pressed()) && mouseOverView)
		{
			offset += Cursor::DeltaF();
		}

		if ((not typing) && Key0.down())
		{
			zoom = 1.0;
			offset = Vec2{ 0, 0 };
		}

		const Mat3x2 viewMat = Mat3x2::Scale(zoom).translated(offset);

		// キャンバス座標でのカーソル位置
		const Vec2 canvasCursor = (Cursor::PosF() - offset) / zoom;

		// ---- 入力 ----
		if ((not typing) && mouseOverView && MouseL.down())
		{
			points << canvasCursor;
		}

		if ((not typing) && KeyBackspace.down() && points)
		{
			points.pop_back();
		}

		if ((not typing) && KeyEnter.down() && (2 <= points.size()))
		{
			Grid<uint8> strokeAlpha(canvasSize, 0);

			krita::PathPainter painter{ strokeAlpha, settings };
			painter.paintPath(ToBezierSegments(points));

			krita::MergeStroke(canvas, strokeAlpha, paintHSV.toColor());
			canvasTexture.fill(canvas);

			lastDabs = painter.dabs();
			lastFlatLines = painter.flatLines();
			points.clear();
		}

		if ((not typing) && KeyC.down())
		{
			canvas.fill(Palette::White);
			canvasTexture.fill(canvas);
			lastDabs.clear();
			lastFlatLines.clear();
		}
		
		if ((not typing) && KeyS.down())
		{
			if (const auto path = Dialog::SaveImage())
			{
				canvas.save(*path);
			}
		}

		// ---- キャンバスの描画 ----
		{
			const ScopedViewport2D viewport{ viewRect };
			const Transformer2D transformer{ viewMat };

			// 画面上で一定の太さ・大きさにするための係数
			const double px = (1.0 / zoom);

			Rect{ canvasSize }.drawShadow(Vec2{ 0, 0 }, (8 * px), (2 * px));

			{
				// 拡大時はピクセルが見えるように最近傍補間
				const ScopedRenderStates2D sampler{ (1.0 <= zoom) ? SamplerState::ClampNearest : SamplerState::ClampLinear };
				canvasTexture.draw();
			}

			// 表示範囲（キャンバス座標）
			const Vec2 visibleTL = (-offset / zoom);
			const Vec2 visibleBR = ((viewRect.size - offset) / zoom);

			if (showPixelGrid && (8.0 <= zoom))
			{
				const int32 gx0 = Max(0, static_cast<int32>(Math::Floor(visibleTL.x)));
				const int32 gy0 = Max(0, static_cast<int32>(Math::Floor(visibleTL.y)));
				const int32 gx1 = Min(canvasSize.x, static_cast<int32>(Math::Ceil(visibleBR.x)));
				const int32 gy1 = Min(canvasSize.y, static_cast<int32>(Math::Ceil(visibleBR.y)));
				const ColorF gridColor{ 0.5, 0.25 };

				for (int32 x = gx0; x <= gx1; ++x)
				{
					Line{ x, gy0, x, gy1 }.draw(px, gridColor);
				}

				for (int32 y = gy0; y <= gy1; ++y)
				{
					Line{ gx0, y, gx1, y }.draw(px, gridColor);
				}
			}

			// 編集中のスプライン （分割で求めた折れ線）
			if (2 <= points.size())
			{
				// 分割結果だけを得るため、ダミーの 1x1 レイヤーに描く
				Grid<uint8> dummy(1, 1, 0);
				krita::PathPainter preview{ dummy, settings };
				preview.paintPath(ToBezierSegments(points));

				for (const auto& line : preview.flatLines())
				{
					line.draw(px, ColorF{ 0.2, 0.4, 1.0, 0.6 });
				}
			}

			for (const auto& p : points)
			{
				Circle{ p, (4 * px) }.drawFrame((1.5 * px), Palette::Orangered);
			}

			if (showDabs)
			{
				for (const auto& line : lastFlatLines)
				{
					line.begin.asCircle(2 * px).draw(Palette::Limegreen);
				}

				for (const auto& p : lastDabs)
				{
					p.asCircle(Min(0.3, 1.5 * px)).draw(Palette::Red);
				}
			}
		}

		// ---- UI ----
		{
			const double x = 1290;
			SimpleGUI::Slider(U"Size", settings.diameter, MinSize, MaxSize, Vec2{ x, 10 }, 120, 110);

			// 入力中でなければ現在の値を表示する
			if (not sizeText.active)
			{
				sizeText.text = U"{:g}"_fmt(settings.diameter);
				sizeText.cursorPos = sizeText.text.size();
			}

			const bool wasTyping = sizeText.active;
			SimpleGUI::TextBox(sizeText, Vec2{ x + 235, 10 }, 65, 6);

			// Enter またはフォーカスが外れたときに確定する
			if (wasTyping && (not sizeText.active))
			{
				if (const auto value = ParseOpt<double>(sizeText.text))
				{
					settings.diameter = Clamp(*value, MinSize, MaxSize);
				}
			}
			SimpleGUI::Slider(U"Spacing {:.2f}"_fmt(settings.spacing), settings.spacing, 0.01, 2.0, Vec2{ x, 50 }, 120, 180, (not settings.autoSpacing));
			SimpleGUI::CheckBox(settings.autoSpacing, U"Auto spacing", Vec2{ x, 90 }, 300);
			SimpleGUI::Slider(U"Fade {:.2f}"_fmt(settings.hardness), settings.hardness, 0.0, 1.0, Vec2{ x, 130 }, 120, 180);
			SimpleGUI::CheckBox(settings.antialiasEdges, U"Antialias edges", Vec2{ x, 170 }, 300);
			SimpleGUI::CheckBox(showPixelGrid, U"Pixel grid", Vec2{ x, 210 }, 300);
			SimpleGUI::CheckBox(showDabs, U"Show dabs / segments", Vec2{ x, 250 }, 300);

			// ブラシの色
			SimpleGUI::ColorPicker(paintHSV, Vec2{ x, 300 });
			const Color paintColor = paintHSV.toColor();
			RectF{ x + 180, 300, 50, 50 }.draw(paintColor).drawFrame(1, Palette::Dimgray);
			font(U"#{}"_fmt(paintColor.toHex())).draw(x + 180, 355, Palette::Black);

			font(U"Zoom: {:.0f}%"_fmt(zoom * 100)).draw(x, 450, Palette::Black);

			if (mouseOverView)
			{
				const Point pixel = canvasCursor.asPoint();
				String info = U"Cursor: ({:.2f}, {:.2f})"_fmt(canvasCursor.x, canvasCursor.y);

				if (InRange(pixel.x, 0, canvasSize.x - 1) && InRange(pixel.y, 0, canvasSize.y - 1))
				{
					const Color c = canvas[pixel];
					info += U"\nPixel ({}, {})  {} {} {}"_fmt(pixel.x, pixel.y, c.r, c.g, c.b);
				}

				font(info).draw(x, 475, Palette::Black);
			}

			font(U"Points: {}  \nDabs(last): {}  \nSegments(last): {}"_fmt(points.size(), lastDabs.size(), lastFlatLines.size())).draw(x, 560, Palette::Black);
			font(U"BS: undo \nC: clear \nS: save PNG").draw(x, 660, Palette::Black);
			
		}
	}
}
